import React, { useState, useMemo, useRef, useCallback } from "react";
import { LineChart, Line, XAxis, YAxis, CartesianGrid, Tooltip, ReferenceLine, ResponsiveContainer } from "recharts";

/* SUSPENSION GEOMETRY MAKER v0.9 — strut + double-wishbone corner types
   X fwd, Y outboard(+), Z up. mm. Origin = contact patch.
   DW hybrid: LBJ + steering arm (Ro) donor-fixed; UBJ + upper arm = adapter-freed (orange). */

const sub=(a,b)=>[a[0]-b[0],a[1]-b[1],a[2]-b[2]],add=(a,b)=>[a[0]+b[0],a[1]+b[1],a[2]+b[2]],
sc=(a,s)=>[a[0]*s,a[1]*s,a[2]*s],dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2],
cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],
norm=(a)=>Math.hypot(a[0],a[1],a[2]),unit=(a)=>{const n=norm(a)||1;return sc(a,1/n);};
function rot(p,O,k,th){const r=sub(p,O),c=Math.cos(th),s=Math.sin(th);return add(O,add(add(sc(r,c),sc(cross(k,r),s)),sc(k,dot(k,r)*(1-c))));}
function alignRot(p,O,u0,u){let ax=cross(u0,u);const sn=norm(ax),cs=dot(u0,u);if(sn<1e-9)return p;ax=sc(ax,1/sn);return rot(p,O,ax,Math.atan2(sn,cs));}
function newton(f,x0){let x=x0;for(let i=0;i<60;i++){const F=f(x),dF=(f(x+1e-4)-F)/1e-4;if(Math.abs(dF)<1e-12)break;let st=F/dF;st=Math.max(-0.3,Math.min(0.3,st));x-=st;if(Math.abs(F)<1e-8)break;}return x;}
function lineX(p1,p2,p3,p4){const d1=[p2[0]-p1[0],p2[1]-p1[1]],d2=[p4[0]-p3[0],p4[1]-p3[1]],den=d1[0]*d2[1]-d1[1]*d2[0];
  if(Math.abs(den)<1e-9)return null;const t=((p3[0]-p1[0])*d2[1]-(p3[1]-p1[1])*d2[0])/den;return [p1[0]+t*d1[0],p1[1]+t*d1[1]];}
function rcFromIC(IC,WCy,hT){if(!IC)return null;const cp=[WCy,0],dd=[cp[0]-IC[0],cp[1]-IC[1]];if(Math.abs(dd[0])<1e-9)return null;return IC[1]+((-hT-IC[0])/dd[0])*dd[1];}

const PT={
  WC:{label:"Wheel centre",grp:"upr"},spinTip:{label:"Spindle axis tip",grp:"upr"},
  LBJ:{label:"Lower ball joint (donor)",grp:"upr"},UBJ:{label:"Upper ball joint — adapter",grp:"adj"},
  T:{label:"Strut top mount",grp:"cha"},
  Cf:{label:"Lower arm inner — front",grp:"cha"},Cr:{label:"Lower arm inner — rear",grp:"cha"},
  Lf:{label:"Lower arm inner — front",grp:"cha"},Lr:{label:"Lower arm inner — rear",grp:"cha"},
  Uf:{label:"Upper arm inner — front",grp:"adj"},Ur:{label:"Upper arm inner — rear",grp:"adj"},
  Ro:{label:"Steer arm outer (donor)",grp:"upr"},Ri:{label:"Tie-rod inner (rack)",grp:"cha"}};
const ORDER={strut:["WC","spinTip","LBJ","Cf","Cr","T","Ro","Ri"],dw:["WC","spinTip","LBJ","UBJ","Lf","Lr","Uf","Ur","Ro","Ri"]};
const UPK={strut:["WC","spinTip","LBJ","Ro"],dw:["WC","spinTip","LBJ","UBJ","Ro"]};
const LINKS={strut:[["Cf","LBJ"],["Cr","LBJ"],["LBJ","T"],["Ri","Ro"],["WC","spinTip"]],
  dw:[["Lf","LBJ"],["Lr","LBJ"],["Uf","UBJ"],["Ur","UBJ"],["UBJ","LBJ"],["Ri","Ro"],["WC","spinTip"]]};
const STRUT={front:{WC:[0,0,310],spinTip:[0,1,310],LBJ:[5,-40,150],Cf:[120,-430,165],Cr:[-180,-430,175],T:[-10,-180,820],Ro:[150,-70,180],Ri:[150,-430,180]},
  rear:{WC:[0,0,310],spinTip:[0,1,310],LBJ:[5,-40,150],Cf:[120,-430,165],Cr:[-180,-430,175],T:[-10,-180,820],Ro:[-150,-70,180],Ri:[-150,-430,180]}};
const DW={front:{WC:[0,0,310],spinTip:[0,1,310],LBJ:[0,-50,150],UBJ:[0,-110,490],Lf:[150,-410,140],Lr:[-150,-410,150],Uf:[150,-330,470],Ur:[-150,-330,470],Ro:[150,-80,180],Ri:[150,-440,180]},
  rear:{WC:[0,0,310],spinTip:[0,1,310],LBJ:[0,-50,150],UBJ:[0,-110,490],Lf:[150,-410,140],Lr:[-150,-410,150],Uf:[150,-330,470],Ur:[-150,-330,470],Ro:[-150,-80,180],Ri:[-150,-440,180]}};
const VEH0={wheelbase:2530,ftrack:1570,rtrack:1570,cogH:300,frontPct:44,brakeBiasF:65};
const DLOCK={strut:{},dw:{WC:1,spinTip:1,LBJ:1,Ro:1}}; // DW: donor upright pre-locked
const steerAxis=(hp,type)=>type==="dw"?sub(hp.UBJ,hp.LBJ):sub(hp.T,hp.LBJ);
const topPt=(hp,type)=>type==="dw"?hp.UBJ:hp.T;

function buildStrut(hp,hT){
  const LBJ0=hp.LBJ.slice(),ax=unit(sub(hp.Cr,hp.Cf)),w=sub(hp.LBJ,hp.Cf),c=add(hp.Cf,sc(ax,dot(w,ax))),u0=unit(sub(hp.T,LBJ0)),Lt=norm(sub(hp.Ro,hp.Ri));
  function solve(th,dR){const LBJ=rot(LBJ0,c,ax,th),u=unit(sub(hp.T,LBJ)),tr=sub(LBJ,LBJ0),b={};
    for(const k of UPK.strut)b[k]=add(alignRot(hp[k],LBJ0,u0,u),tr);
    const Ri=add(hp.Ri,[0,dR,0]),phi=newton((p)=>norm(sub(rot(b.Ro,LBJ,u,p),Ri))-Lt,0),P={LBJ};
    for(const k of UPK.strut)P[k]=rot(b[k],LBJ,u,phi);
    const sp=unit(sub(P.spinTip,P.WC)),inner=[(hp.Cf[1]+hp.Cr[1])/2,(hp.Cf[2]+hp.Cr[2])/2];
    const uYZ=[u[1],u[2]],perp=[-uYZ[1],uYZ[0]],T=[hp.T[1],hp.T[2]];
    const IC=lineX([P.LBJ[1],P.LBJ[2]],inner,T,[T[0]+perp[0],T[1]+perp[1]]);
    return {P,travel:P.WC[2]-hp.WC[2],camber:-Math.atan2(sp[2],sp[1])*180/Math.PI,toe:Math.atan2(sp[0],sp[1])*180/Math.PI,
      halftrack:P.WC[1]-hp.WC[1],rcH:rcFromIC(IC,P.WC[1],hT),steer:phi*180/Math.PI};}
  return {solve};}

function buildDW(hp,hT){
  const aL=unit(sub(hp.Lr,hp.Lf)),cL=add(hp.Lf,sc(aL,dot(sub(hp.LBJ,hp.Lf),aL)));
  const aU=unit(sub(hp.Ur,hp.Uf)),cU=add(hp.Uf,sc(aU,dot(sub(hp.UBJ,hp.Uf),aU)));
  const dUL=norm(sub(hp.UBJ,hp.LBJ)),n0=unit(sub(hp.UBJ,hp.LBJ)),Lt=norm(sub(hp.Ro,hp.Ri));
  function solve(thL,dR){const LBJ=rot(hp.LBJ,cL,aL,thL);
    const thU=newton((t)=>norm(sub(rot(hp.UBJ,cU,aU,t),LBJ))-dUL,thL),UBJ=rot(hp.UBJ,cU,aU,thU),np=unit(sub(UBJ,LBJ));
    const base=(X)=>add(alignRot(X,hp.LBJ,n0,np),sub(LBJ,hp.LBJ));
    const Ri=add(hp.Ri,[0,dR,0]),RoB=base(hp.Ro),phi=newton((p)=>norm(sub(rot(RoB,LBJ,np,p),Ri))-Lt,0),P={};
    for(const k of UPK.dw)P[k]=rot(base(hp[k]),LBJ,np,phi);
    const sp=unit(sub(P.spinTip,P.WC));
    const lowIn=[(hp.Lf[1]+hp.Lr[1])/2,(hp.Lf[2]+hp.Lr[2])/2],upIn=[(hp.Uf[1]+hp.Ur[1])/2,(hp.Uf[2]+hp.Ur[2])/2];
    const IC=lineX([P.LBJ[1],P.LBJ[2]],lowIn,[P.UBJ[1],P.UBJ[2]],upIn);
    return {P,travel:P.WC[2]-hp.WC[2],camber:-Math.atan2(sp[2],sp[1])*180/Math.PI,toe:Math.atan2(sp[0],sp[1])*180/Math.PI,
      halftrack:P.WC[1]-hp.WC[1],rcH:rcFromIC(IC,P.WC[1],hT),steer:phi*180/Math.PI};}
  return {solve};}

const makeSolver=(hp,type,hT)=>type==="dw"?buildDW(hp,hT):buildStrut(hp,hT);

function staticMetrics(hp,type){const axis=steerAxis(hp,type),kpi=Math.atan2(-axis[1],axis[2])*180/Math.PI,caster=Math.atan2(-axis[0],axis[2])*180/Math.PI;
  const t=(0-hp.LBJ[2])/axis[2],gy=hp.LBJ[1]+t*axis[1],gx=hp.LBJ[0]+t*axis[0],sp=unit(sub(hp.spinTip,hp.WC));
  return {kpi,caster,scrub:hp.WC[1]-gy,trail:gx-hp.WC[0],camber:-Math.atan2(sp[2],sp[1])*180/Math.PI,toe:Math.atan2(sp[0],sp[1])*180/Math.PI};}
function sweep(hp,type,hT){const {solve}=makeSolver(hp,type,hT),rows=[];
  for(let th=-0.22;th<=0.221;th+=0.01){const r=solve(th,0);if(r.travel>-65&&r.travel<65)rows.push({travel:+r.travel.toFixed(1),camber:+r.camber.toFixed(3),toe:+r.toe.toFixed(3),rcH:r.rcH==null?null:+r.rcH.toFixed(1),halftrack:+r.halftrack.toFixed(2)});}
  rows.sort((a,b)=>a.travel-b.travel);const near=rows.filter(r=>Math.abs(r.travel)<20);let bs=null;
  if(near.length>2){const a=near[0],b=near[near.length-1];bs=(b.toe-a.toe)/(b.travel-a.travel);}return {rows,bsGrad:bs};}
function elevation(hp,type,hT){const toV=(yz)=>[yz[0]+hT,yz[1]],lbj=[hp.LBJ[1],hp.LBJ[2]];let IC=null,arms=[];
  if(type==="dw"){const lowIn=[(hp.Lf[1]+hp.Lr[1])/2,(hp.Lf[2]+hp.Lr[2])/2],upIn=[(hp.Uf[1]+hp.Ur[1])/2,(hp.Uf[2]+hp.Ur[2])/2],ubj=[hp.UBJ[1],hp.UBJ[2]];
    IC=lineX(lbj,lowIn,ubj,upIn);arms=[[lbj,lowIn],[ubj,upIn]];}
  else{const inner=[(hp.Cf[1]+hp.Cr[1])/2,(hp.Cf[2]+hp.Cr[2])/2],u=unit(sub(hp.T,hp.LBJ)),uYZ=[u[1],u[2]],perp=[-uYZ[1],uYZ[0]],T=[hp.T[1],hp.T[2]];
    IC=lineX(lbj,inner,T,[T[0]+perp[0],T[1]+perp[1]]);arms=[[lbj,inner],[lbj,T]];}
  const rcH=rcFromIC(IC,hp.WC[1],hT),m=staticMetrics(hp,type);
  return {ht:hT,rcH,IC:IC?toV(IC):null,camber:m.camber,arms:arms.map(([a,b])=>[toV(a),toV(b)])};}
function sideIC(hp,type){const {solve}=makeSolver(hp,type),e=0.02,a=solve(e,0).P,b=solve(-e,0).P;
  const vW=[a.WC[0]-b.WC[0],a.WC[2]-b.WC[2]],vL=[a.LBJ[0]-b.LBJ[0],a.LBJ[2]-b.LBJ[2]],WC=[hp.WC[0],hp.WC[2]],LB=[hp.LBJ[0],hp.LBJ[2]];
  const pW=[-vW[1],vW[0]],pL=[-vL[1],vL[0]],den=pW[0]*(-pL[1])-pW[1]*(-pL[0]);if(Math.abs(den)<1e-6)return null;
  const t=((LB[0]-WC[0])*(-pL[1])-(LB[1]-WC[1])*(-pL[0]))/den;return [WC[0]+t*pW[0],WC[1]+t*pW[1]];}
function antiDive(hp,type,L,h,Kbf){const IC=sideIC(hp,type);if(!IC)return null;return (IC[1]/((hp.WC[0]-IC[0])||1e-9))*(L/h)*Kbf*100;}
function antiSquat(hp,type,L,h){const IC=sideIC(hp,type);if(!IC)return null;return ((IC[1]-hp.WC[2])/((IC[0]-hp.WC[0])||1e-9))*(L/h)*100;}
function ackermannStatic(hp,type,L,hf){const LBJ=hp.LBJ,Ro=hp.Ro,top=topPt(hp,type),tz=(Ro[2]-LBJ[2])/((top[2]-LBJ[2])||1e-9);
  const Kv=[L+LBJ[0]+tz*(top[0]-LBJ[0]),hf+LBJ[1]+tz*(top[1]-LBJ[1])],Rov=[L+Ro[0],hf+Ro[1]],dir=[Rov[0]-Kv[0],Rov[1]-Kv[1]];
  let Y0=null,pct=null,Xconv=null;
  if(Math.abs(dir[0])>1e-9){const s=(0-Kv[0])/dir[0];Y0=Kv[1]+s*dir[1];pct=(1-Y0/(Kv[1]||1e-9))*100;}
  if(Math.abs(dir[1])>1e-9){const t=-Kv[1]/dir[1];Xconv=Kv[0]+t*dir[0];}
  return {Kv,Rov,dir,Y0,pct,Xconv};}
function ackermannDynamic(dR,dL,L,track){const aR=Math.abs(dR)*Math.PI/180,aL=Math.abs(dL)*Math.PI/180;
  if(Math.max(aR,aL)<1.5*Math.PI/180)return null;const dIn=Math.max(aR,aL),dOut=Math.min(aR,aL);return ((1/Math.tan(dOut)-1/Math.tan(dIn))/(track/L))*100;}

// ---- target solver ----
const TARGETS=[{key:"camber",label:"Static camber",unit:"°"},{key:"toe",label:"Static toe",unit:"°"},{key:"caster",label:"Caster",unit:"°"},{key:"kpi",label:"KPI",unit:"°"},{key:"scrub",label:"Scrub radius",unit:"mm"},{key:"rcH",label:"Roll-centre height",unit:"mm"},{key:"camberGain",label:"Camber gain",unit:"°/cm"},{key:"bumpSteer",label:"Bump steer",unit:"°/cm"},{key:"ack",label:"Ackermann",unit:"%"},{key:"antiDive",label:"Anti-dive",unit:"%"},{key:"antiSquat",label:"Anti-squat",unit:"%"}];
const TOL={camber:0.1,toe:0.05,caster:0.2,kpi:0.2,scrub:2,rcH:5,camberGain:0.1,bumpSteer:0.02,ack:5,antiDive:5,antiSquat:5};
const DEP={camber:()=>["spinTip","WC"],toe:()=>["spinTip","WC"],
  caster:(t)=>t==="dw"?["LBJ","UBJ","WC"]:["LBJ","T","WC"],kpi:(t)=>t==="dw"?["LBJ","UBJ"]:["LBJ","T"],scrub:(t)=>t==="dw"?["LBJ","UBJ","WC"]:["LBJ","T","WC"],
  rcH:(t)=>t==="dw"?["LBJ","UBJ","Lf","Lr","Uf","Ur","WC"]:["LBJ","Cf","Cr","T","WC"],camberGain:(t)=>t==="dw"?["LBJ","UBJ","Lf","Lr","Uf","Ur"]:["LBJ","Cf","Cr","T"],
  bumpSteer:(t)=>t==="dw"?["Ri","Ro","LBJ","UBJ","Lf","Lr","Uf","Ur"]:["Ri","Ro","LBJ","Cf","Cr","T"],ack:(t)=>t==="dw"?["LBJ","Ro","UBJ","Ri"]:["LBJ","Ro","T","Ri"],
  antiDive:(t)=>t==="dw"?["LBJ","UBJ","Lf","Lr","Uf","Ur","WC"]:["LBJ","Cf","Cr","T","WC"],antiSquat:(t)=>t==="dw"?["LBJ","UBJ","Lf","Lr","Uf","Ur","WC"]:["LBJ","Cf","Cr","T","WC"]};
const reachable=(key,type,locks)=>DEP[key](type).some(k=>ORDER[type].includes(k)&&!locks[k]);
function metricsAll(hp,type,c){const st=staticMetrics(hp,type),S=makeSolver(hp,type,c.hT),sp=S.solve(0.04,0),sm=S.solve(-0.04,0),dt=(sp.travel-sm.travel)||1;
  return {camber:st.camber,toe:st.toe,caster:st.caster,kpi:st.kpi,scrub:st.scrub,rcH:S.solve(0,0).rcH,
    camberGain:(sp.camber-sm.camber)/dt*10,bumpSteer:(sp.toe-sm.toe)/dt*10,
    ack:ackermannStatic(hp,type,c.wheelbase,c.track/2).pct,antiDive:antiDive(hp,type,c.wheelbase,c.cogH,c.brakeBiasF/100),antiSquat:antiSquat(hp,type,c.wheelbase,c.cogH)};}
function solveLin(A,b){const n=b.length,M=A.map((r,i)=>[...r,b[i]]);for(let c=0;c<n;c++){let p=c;for(let r=c+1;r<n;r++)if(Math.abs(M[r][c])>Math.abs(M[p][c]))p=r;if(Math.abs(M[p][c])<1e-12)return null;[M[c],M[p]]=[M[p],M[c]];for(let r=0;r<n;r++){if(r===c)continue;const f=M[r][c]/M[c][c];for(let k=c;k<=n;k++)M[r][k]-=f*M[c][k];}}return M.map((r,i)=>r[n]/r[i]);}
function lmSolve(hp0,type,ctx,free,targets){
  const x0=free.map(v=>hp0[v.k][v.i]);let x=x0.slice();const box=200;
  const apply=(xx)=>{const hp=clone(hp0);free.forEach((v,j)=>{hp[v.k][v.i]=xx[j];});return hp;};
  const evalx=(xx)=>{let m;try{m=metricsAll(apply(xx),type,ctx);}catch(e){return null;}const r=[];for(const t of targets){const v=m[t.key];if(v==null||isNaN(v))return null;r.push((v-t.value)/TOL[t.key]);}return r;};
  const cost=(r)=>r.reduce((s,v)=>s+v*v,0);
  let r=evalx(x);if(!r)return {error:"Starting geometry is invalid for these targets."};
  let C=cost(r),lambda=1e-2;
  for(let it=0;it<80;it++){const n=x.length,m=targets.length,J=Array.from({length:m},()=>new Array(n).fill(0));
    for(let j=0;j<n;j++){const xp=x.slice();xp[j]+=1;const xm=x.slice();xm[j]-=1;const rp=evalx(xp),rm=evalx(xm);
      if(rp&&rm)for(let i=0;i<m;i++)J[i][j]=(rp[i]-rm[i])/2;else if(rp)for(let i=0;i<m;i++)J[i][j]=rp[i]-r[i];else if(rm)for(let i=0;i<m;i++)J[i][j]=r[i]-rm[i];}
    const JtJ=Array.from({length:n},()=>new Array(n).fill(0)),Jtr=new Array(n).fill(0);
    for(let a=0;a<n;a++){for(let b=0;b<n;b++){let s=0;for(let i=0;i<m;i++)s+=J[i][a]*J[i][b];JtJ[a][b]=s;}let s=0;for(let i=0;i<m;i++)s+=J[i][a]*r[i];Jtr[a]=s;}
    let improved=false;
    for(let tr=0;tr<12;tr++){const A=JtJ.map((row,a)=>row.map((v,b)=>v+(a===b?lambda+1e-9:0)));const dx=solveLin(A,Jtr.map(v=>-v));if(!dx){lambda*=4;continue;}
      const xn=x.map((v,j)=>Math.max(x0[j]-box,Math.min(x0[j]+box,v+dx[j])));const rn=evalx(xn);
      if(rn){const Cn=cost(rn);if(Cn<C-1e-9){x=xn;r=rn;C=Cn;lambda=Math.max(lambda/3,1e-9);improved=true;break;}}lambda*=4;}
    if(!improved)break;if(Math.sqrt(C/targets.length)<1e-3)break;}
  const mF=metricsAll(apply(x),type,ctx);
  return {hp:apply(x),report:targets.map(t=>({key:t.key,target:t.value,got:mF[t.key],within:mF[t.key]!=null&&Math.abs(mF[t.key]-t.value)<TOL[t.key]})),rms:Math.sqrt(C/targets.length)};}

const swEquations=(F,R)=>{const L=["' Suspension hardpoints (mm). Equations > Link to external file.","' Suspension Geometry Maker v0.9",""];
  const emit=(p,c)=>ORDER[c.type].forEach(k=>{const v=c.hp[k];["x","y","z"].forEach((a,i)=>L.push(`"${p}_${k}_${a}"= ${v[i]}`));});
  L.push(`' FRONT (${F.type})`);emit("FL",F);L.push("",`' REAR (${R.type})`);emit("RL",R);return L.join("\n");};
const xyzPoints=(c)=>ORDER[c.type].map(k=>c.hp[k].join("\t")).join("\n");
function download(n,t){const b=new Blob([t],{type:"text/plain"}),u=URL.createObjectURL(b),a=document.createElement("a");a.href=u;a.download=n;a.click();URL.revokeObjectURL(u);}

const ACCENT="#f5a524",CY="#38bdf8",GREEN="#a3e635",PINK="#f472b6",GRID="#26262b",BG="#0d0e11",PANEL="#15161a";
const GRPCOL={upr:CY,cha:"#8a8b92",adj:ACCENT};
const VIEWS={front:{name:"FRONT",hx:1,hy:2,fx:-1,fy:1,xl:"Y outboard →",yl:"Z up"},side:{name:"SIDE",hx:0,hy:2,fx:1,fy:1,xl:"X fwd →",yl:"Z up"},top:{name:"TOP",hx:0,hy:1,fx:1,fy:-1,xl:"X fwd →",yl:"Y out"}};
const ackColor=(p)=>p==null?"#7a7b82":(p>=85&&p<=115)?GREEN:(p>=60&&p<=140)?ACCENT:"#f06868";

export default function App(){
  const [tab,setTab]=useState("editor");
  const [corner,setCorner]=useState("front");
  const [data,setData]=useState(()=>({front:{type:"strut",hp:clone(STRUT.front),locks:{}},rear:{type:"strut",hp:clone(STRUT.rear),locks:{}}}));
  const [veh,setVeh]=useState(VEH0);
  const [view,setView]=useState("front");
  const [sel,setSel]=useState("LBJ");
  const [steer,setSteer]=useState(0);
  const C=data[corner],type=C.type,hp=C.hp,locks=C.locks||{};
  const hT=(corner==="front"?veh.ftrack:veh.rtrack)/2;
  const setHP=(n)=>setData(d=>({...d,[corner]:{...d[corner],hp:n}}));
  const setType=(t)=>{setData(d=>({...d,[corner]:{type:t,hp:clone((t==="dw"?DW:STRUT)[corner]),locks:{...DLOCK[t]}}}));setSel("LBJ");};
  const toggleLock=(k)=>setData(d=>{const lk={...(d[corner].locks||{})};if(lk[k])delete lk[k];else lk[k]=1;return {...d,[corner]:{...d[corner],locks:lk}};});
  const setVehK=(k,val)=>setVeh(v=>({...v,[k]:parseFloat(val)||0}));
  const sw=useMemo(()=>makeSolver(hp,type,hT),[hp,type,hT]);
  const stat=useMemo(()=>staticMetrics(hp,type),[hp,type]);
  const swp=useMemo(()=>sweep(hp,type,hT),[hp,type,hT]);
  const steered=useMemo(()=>sw.solve(0,steer),[sw,steer]);
  const setComp=(k,i,val)=>{const v=hp[k].slice();v[i]=parseFloat(val)||0;setHP({...hp,[k]:v});};
  const [tgt,setTgt]=useState({});const [sres,setSres]=useState(null);const [snap,setSnap]=useState(null);
  const ctx={hT,wheelbase:veh.wheelbase,track:(corner==="front"?veh.ftrack:veh.rtrack),cogH:veh.cogH,brakeBiasF:veh.brakeBiasF};
  const liveMetrics=useMemo(()=>{try{return metricsAll(hp,type,ctx);}catch{return null;}},[hp,type,veh.wheelbase,hT,veh.cogH,veh.brakeBiasF,corner]);
  const runSolve=()=>{const free=[];ORDER[type].forEach(k=>{if(!locks[k])for(let i=0;i<3;i++)free.push({k,i});});
    const targets=TARGETS.filter(t=>tgt[t.key]&&tgt[t.key].on&&reachable(t.key,type,locks)).map(t=>({key:t.key,value:+tgt[t.key].val}));
    if(!targets.length){setSres({error:"Enable at least one reachable target with a value."});return;}
    if(!free.length){setSres({error:"Unlock at least one point for the solver to move."});return;}
    const res=lmSolve(hp,type,ctx,free,targets);if(res.error){setSres(res);return;}
    setSnap(clone(hp));setData(d=>({...d,[corner]:{...d[corner],hp:res.hp}}));setSres({...res,n:free.length,m:targets.length});};
  const undoSolve=()=>{if(snap){setData(d=>({...d,[corner]:{...d[corner],hp:snap}}));setSnap(null);setSres(null);}};

  return (
    <div style={{background:BG,minHeight:"100vh",color:"#e7e7ea",fontFamily:"'JetBrains Mono',ui-monospace,monospace",WebkitTextSizeAdjust:"100%",overflowX:"hidden"}}>
      <style>{`@import url('https://fonts.googleapis.com/css2?family=Archivo:wght@600;800&family=JetBrains+Mono:wght@400;500;700&display=swap');
        *{box-sizing:border-box} input{font-family:'JetBrains Mono',monospace} input[type=number]::-webkit-inner-spin-button{opacity:.4}
        ::-webkit-scrollbar{height:8px;width:8px}::-webkit-scrollbar-thumb{background:#33343a;border-radius:4px}`}</style>
      <div style={{maxWidth:1120,margin:"0 auto"}}>
        <div style={{borderBottom:`1px solid ${GRID}`,padding:12,display:"flex",flexDirection:"column",gap:8}}>
          <div style={{fontFamily:"'Archivo',sans-serif",fontWeight:800,fontSize:17,letterSpacing:"-0.02em"}}>SUSPENSION GEOMETRY MAKER <span style={{color:ACCENT}}>v0.9</span></div>
          <div style={{display:"flex",gap:6}}>{[["editor","EDITOR"],["diagrams","DIAGRAMS"],["solver","SOLVER"]].map(([t,l])=>(<button key={t} onClick={()=>setTab(t)} style={{...tabBig(tab===t),flex:1}}>{l}</button>))}</div>
          <div style={{display:"flex",gap:6}}>{["front","rear"].map(c=>(<button key={c} onClick={()=>setCorner(c)} style={{...tabBtn(corner===c),flex:1}}>{c.toUpperCase()} · {data[c].type==="dw"?"DW":"STRUT"}</button>))}</div>
        </div>

        {tab==="editor"?(
          <div style={{display:"flex",flexWrap:"wrap"}}>
            <div style={{flex:"3 1 360px",minWidth:300,padding:12}}>
              <div style={{display:"grid",gridTemplateColumns:"repeat(3,1fr)",gap:6,marginBottom:10}}>
                {[["wheelbase","Wheelbase"],["ftrack","Front track"],["rtrack","Rear track"]].map(([k,l])=>{const drives=(k==="ftrack"&&corner==="front")||(k==="rtrack"&&corner==="rear");
                  return <div key={k} style={{background:PANEL,border:`1px solid ${drives?ACCENT:GRID}`,borderRadius:6,padding:"4px 7px"}}>
                    <div style={{fontSize:8,color:drives?ACCENT:"#7a7b82"}}>{l} mm{drives?" ◂ drives":""}</div>
                    <input type="number" inputMode="numeric" value={veh[k]} onChange={e=>setVehK(k,e.target.value)} style={{...inp,fontSize:15,padding:"5px 4px"}}/></div>;})}
              </div>
              <div style={{display:"flex",gap:6,marginBottom:10,flexWrap:"wrap"}}>{Object.keys(VIEWS).map(v=>(<button key={v} onClick={()=>setView(v)} style={tabBtn(view===v)}>{VIEWS[v].name}</button>))}</div>
              <div style={{display:"flex",alignItems:"center",gap:8,marginBottom:10}}>
                <span style={{fontSize:10,color:"#7a7b82"}}>STEER</span><input type="range" min={-40} max={40} value={steer} onChange={e=>setSteer(+e.target.value)} style={{accentColor:ACCENT,flex:1}}/>
                <span style={{fontSize:11,color:ACCENT,minWidth:80,textAlign:"right"}}>{steer}mm·{steered.steer.toFixed(1)}°</span></div>
              <GeoView hp={hp} type={type} locks={locks} view={VIEWS[view]} sel={sel} setSel={setSel} setHP={setHP}/>
              <div style={{display:"flex",gap:6,marginTop:10,flexWrap:"wrap"}}>
                <button style={btn} onClick={()=>download("hardpoints_equations.txt",swEquations(data.front,data.rear))}>↓ SOLIDWORKS</button>
                <button style={btn} onClick={()=>download(`${corner}_${type}_xyz.txt`,xyzPoints(C))}>↓ XYZ</button>
                <button style={btn} onClick={()=>download("hardpoints.json",JSON.stringify({data,veh},null,2))}>↓ JSON</button>
                <label style={{...btn,cursor:"pointer"}}>↑ LOAD<input type="file" accept=".json" style={{display:"none"}} onChange={e=>{const f=e.target.files[0];if(!f)return;const r=new FileReader();r.onload=()=>{try{const j=JSON.parse(r.result);if(j.data){setData(j.data);if(j.veh)setVeh(j.veh);}}catch{}};r.readAsText(f);}}/></label>
              </div>
              <div style={{display:"grid",gridTemplateColumns:"repeat(auto-fit,minmax(260px,1fr))",gap:12,marginTop:14}}>
                <Plot title="CAMBER vs BUMP" data={swp.rows} y="camber" unit="°" color={ACCENT}/>
                <Plot title="BUMP STEER (toe)" data={swp.rows} y="toe" unit="°" color={CY}/>
                <Plot title="ROLL CENTRE HEIGHT" data={swp.rows} y="rcH" unit="mm" color={GREEN}/>
                <Plot title="HALF-TRACK CHANGE" data={swp.rows} y="halftrack" unit="mm" color={PINK}/>
              </div>
            </div>
            <div style={{flex:"1 1 280px",minWidth:270,maxWidth:420,padding:12,borderTop:`1px solid ${GRID}`}}>
              <SectionTitle>CORNER TYPE</SectionTitle>
              <div style={{display:"flex",gap:6,marginBottom:6}}>{[["strut","MacPherson"],["dw","Double wishbone"]].map(([t,l])=>(<button key={t} onClick={()=>setType(t)} style={{...tabBtn(type===t),flex:1,fontSize:10}}>{l}</button>))}</div>
              {type==="dw"&&<div style={{fontSize:9,color:"#7a7b82",marginBottom:8,lineHeight:1.5}}>Hybrid adapter build: <span style={{color:CY}}>cyan</span>=donor upright (fixed), <span style={{color:ACCENT}}>orange</span>=adapter-freed (UBJ + upper arm), grey=chassis pickups.</div>}
              <SectionTitle style={{marginTop:6}}>HARD POINTS</SectionTitle>
              <div style={{fontSize:10,color:"#7a7b82",marginBottom:8}}>tap a row to highlight · drag points in the view</div>
              <div style={{display:"flex",flexDirection:"column",gap:5}}>
                {ORDER[type].map(k=>{const p=PT[k];return (
                  <div key={k} onClick={()=>setSel(k)} style={{background:sel===k?"#1f2128":PANEL,border:`1px solid ${sel===k?ACCENT:GRID}`,borderRadius:6,padding:"7px 9px",cursor:"pointer"}}>
                    <div style={{display:"flex",justifyContent:"space-between",alignItems:"center",gap:6}}><span style={{fontSize:12,fontWeight:700,color:GRPCOL[p.grp]}}>{k}</span>
                      <div style={{display:"flex",alignItems:"center",gap:6}}><span style={{fontSize:8,color:GRPCOL[p.grp]}}>{p.grp==="upr"?"UPRIGHT":p.grp==="adj"?"ADJ":"CHASSIS"}</span>
                        <button onClick={(e)=>{e.stopPropagation();toggleLock(k);}} style={{background:locks[k]?ACCENT:"transparent",color:locks[k]?"#0d0e11":"#7a7b82",border:`1px solid ${locks[k]?ACCENT:GRID}`,borderRadius:4,padding:"2px 6px",fontSize:8,fontWeight:700,cursor:"pointer",fontFamily:"'JetBrains Mono',monospace"}}>{locks[k]?"LOCKED":"free"}</button></div></div>
                    <div style={{fontSize:9,color:"#7a7b82",marginBottom:5}}>{p.label}</div>
                    <div style={{display:"grid",gridTemplateColumns:"1fr 1fr 1fr",gap:5}}>
                      {[0,1,2].map(i=>(<div key={i} style={{display:"flex",alignItems:"center",gap:3}}><span style={{fontSize:10,color:ACCENT,width:8}}>{"XYZ"[i]}</span>
                        <input type="number" inputMode="numeric" value={hp[k][i]} onChange={e=>setComp(k,i,e.target.value)} style={{...inp,fontSize:16,padding:"7px 5px"}}/></div>))}
                    </div></div>);})}
              </div>
              <SectionTitle style={{marginTop:16}}>STATIC GEOMETRY</SectionTitle>
              <Metrics rows={[["Camber",stat.camber,"°"],["Toe",stat.toe,"°"],["Caster",stat.caster,"°"],["KPI",stat.kpi,"°"],["Scrub",stat.scrub,"mm"],["Trail",stat.trail,"mm"],["Bump steer",swp.bsGrad==null?null:swp.bsGrad*10,"°/cm"]]}/>
            </div>
          </div>
        ):tab==="diagrams"?(<DiagramsTab data={data} veh={veh} setVeh={setVeh} steer={steer} setSteer={setSteer}/>
        ):(<SolverTab corner={corner} type={type} locks={locks} live={liveMetrics} tgt={tgt} setTgt={setTgt} runSolve={runSolve} undoSolve={undoSolve} sres={sres} hasSnap={!!snap}/>)}
      </div>
    </div>);
}

function DiagramsTab({data,veh,setVeh,steer,setSteer}){
  const F=data.front,R=data.rear;
  const solF=useMemo(()=>makeSolver(F.hp,F.type,veh.ftrack/2),[F,veh.ftrack]);
  const elF=useMemo(()=>elevation(F.hp,F.type,veh.ftrack/2),[F,veh.ftrack]);
  const elR=useMemo(()=>elevation(R.hp,R.type,veh.rtrack/2),[R,veh.rtrack]);
  const dR=useMemo(()=>solF.solve(0,steer).toe,[solF,steer]);
  const dL=useMemo(()=>-solF.solve(0,-steer).toe,[solF,steer]);
  const icF=useMemo(()=>sideIC(F.hp,F.type),[F]);
  const icR=useMemo(()=>sideIC(R.hp,R.type),[R]);
  const adF=useMemo(()=>antiDive(F.hp,F.type,veh.wheelbase,veh.cogH,veh.brakeBiasF/100),[F,veh]);
  const asR=useMemo(()=>antiSquat(R.hp,R.type,veh.wheelbase,veh.cogH),[R,veh]);
  const ackS=useMemo(()=>ackermannStatic(F.hp,F.type,veh.wheelbase,veh.ftrack/2),[F,veh.wheelbase,veh.ftrack]);
  const ackD=useMemo(()=>ackermannDynamic(dR,dL,veh.wheelbase,veh.ftrack),[dR,dL,veh.wheelbase,veh.ftrack]);
  const setV=(k,val)=>setVeh(v=>({...v,[k]:parseFloat(val)||0}));
  const pair={display:"grid",gridTemplateColumns:"repeat(auto-fit,minmax(320px,1fr))",gap:12};
  return (
    <div style={{padding:12}}>
      <SectionTitle>VEHICLE PARAMETERS</SectionTitle>
      <div style={{display:"grid",gridTemplateColumns:"repeat(auto-fit,minmax(120px,1fr))",gap:8,marginBottom:10}}>
        {[["wheelbase","Wheelbase mm"],["ftrack","Front track mm"],["rtrack","Rear track mm"],["cogH","CoG height mm"],["frontPct","Front mass %"],["brakeBiasF","Front brake %"]].map(([k,l])=>(
          <div key={k} style={{background:PANEL,border:`1px solid ${GRID}`,borderRadius:6,padding:"6px 8px"}}>
            <div style={{fontSize:9,color:"#7a7b82",marginBottom:3}}>{l}</div>
            <input type="number" inputMode="numeric" value={veh[k]} onChange={e=>setV(k,e.target.value)} style={{...inp,fontSize:16,padding:"6px 5px"}}/></div>))}
      </div>
      <div style={{display:"flex",alignItems:"center",gap:8,marginBottom:14}}>
        <span style={{fontSize:11,color:"#7a7b82"}}>STEER</span><input type="range" min={-40} max={40} value={steer} onChange={e=>setSteer(+e.target.value)} style={{accentColor:ACCENT,flex:1,maxWidth:360}}/>
        <span style={{fontSize:11,color:ACCENT,minWidth:130,textAlign:"right"}}>rack {steer} · R {dR.toFixed(1)}° L {dL.toFixed(1)}°</span>
      </div>
      <div style={pair}>
        <ElevationView title={`FRONT AXLE — ${F.type==="dw"?"double wishbone":"strut"}`} el={elF} cogH={veh.cogH}/>
        <ElevationView title={`REAR AXLE — ${R.type==="dw"?"double wishbone":"strut"}`} el={elR} cogH={veh.cogH}/>
      </div>
      <div style={{marginTop:12}}><TopView veh={veh} ackS={ackS} ackD={ackD}/></div>
      <div style={{...pair,marginTop:12}}>
        <SideView mode="rollaxis" veh={veh} rcF={elF.rcH} rcR={elR.rcH}/>
        <SideView mode="antidive" veh={veh} icF={icF} icR={icR} adF={adF} asR={asR}/>
      </div>
      <div style={{marginTop:12,fontSize:10,color:"#7a7b82",lineHeight:1.7}}>
        <b style={{color:"#bcbdc4"}}>Reading:</b> elevation lines run from each contact patch through that side's instant centre → cross the centreline at the <b style={{color:GREEN}}>roll centre</b>; gap up to the <b style={{color:PINK}}>CoG</b> is the roll-moment arm. Front RC {fmt(elF.rcH)} / rear RC {fmt(elR.rcH)} mm. Top view: <b style={{color:ACCENT}}>steering-arm lines</b> should converge at the <b style={{color:GREEN}}>rear-axle centre</b> for 100% Ackermann. Side views show the <b style={{color:GREEN}}>roll axis</b> and <b style={{color:ACCENT}}>anti-dive</b>/<b style={{color:CY}}>anti-squat</b>.
      </div>
    </div>);
}

function SolverTab({corner,type,locks,live,tgt,setTgt,runSolve,undoSolve,sres,hasSnap}){
  const freeKeys=ORDER[type].filter(k=>!locks[k]),lockedKeys=ORDER[type].filter(k=>locks[k]);
  const setT=(key,patch)=>setTgt(s=>({...s,[key]:{...(s[key]||{on:false,val:null}),...patch}}));
  const initVal=(key)=>{const c=live?live[key]:null;return c==null?0:+c.toFixed(2);};
  return (
    <div style={{padding:12,maxWidth:780}}>
      <SectionTitle>TARGET SOLVER — {corner} corner ({type==="dw"?"double wishbone":"strut"})</SectionTitle>
      <div style={{fontSize:10,color:"#7a7b82",lineHeight:1.6,marginBottom:10}}>
        Moves <b style={{color:ACCENT}}>free</b> points (damped least-squares) to hit enabled targets, never touching <b style={{color:"#cfd0d6"}}>locked</b> points. Free: {freeKeys.join(", ")||"none"} ({freeKeys.length*3} coords). Locked: {lockedKeys.join(", ")||"none"}. Adjust locks in EDITOR.
      </div>
      <div style={{display:"flex",flexDirection:"column",gap:5}}>
        {TARGETS.map(t=>{const reach=reachable(t.key,type,locks),cur=live?live[t.key]:null,st=tgt[t.key]||{};
          return <div key={t.key} style={{display:"flex",alignItems:"center",gap:8,background:PANEL,border:`1px solid ${st.on&&reach?ACCENT:GRID}`,borderRadius:6,padding:"7px 9px",opacity:reach?1:0.5}}>
            <input type="checkbox" checked={!!st.on} disabled={!reach} onChange={e=>setT(t.key,{on:e.target.checked,val:st.val==null?initVal(t.key):st.val})} style={{accentColor:ACCENT,width:18,height:18,flexShrink:0}}/>
            <div style={{flex:1,minWidth:0}}>
              <div style={{fontSize:12,fontWeight:700}}>{t.label} <span style={{fontSize:9,color:"#7a7b82"}}>{t.unit}</span></div>
              <div style={{fontSize:9,color:"#7a7b82"}}>now {cur==null?"—":cur.toFixed(2)}{reach?"":" · fixed by locked points"}</div></div>
            <input type="number" inputMode="numeric" disabled={!reach||!st.on} value={st.val==null?"":st.val} placeholder={String(initVal(t.key))} onChange={e=>setT(t.key,{val:e.target.value})} style={{...inp,width:84,fontSize:16,padding:"6px 6px",opacity:(!reach||!st.on)?0.4:1,flexShrink:0}}/>
          </div>;})}
      </div>
      <div style={{display:"flex",gap:8,marginTop:12}}>
        <button onClick={runSolve} style={{...btn,background:ACCENT,color:"#0d0e11",border:`1px solid ${ACCENT}`,flex:1,padding:"11px",fontSize:13}}>SOLVE</button>
        <button onClick={undoSolve} disabled={!hasSnap} style={{...btn,opacity:hasSnap?1:0.4,padding:"11px 16px"}}>UNDO</button>
      </div>
      {sres&&(sres.error?<div style={{marginTop:12,background:"#241a1a",border:"1px solid #f06868",borderRadius:6,padding:10,fontSize:11,color:"#f0a0a0"}}>{sres.error}</div>:
        <div style={{marginTop:12}}>
          <div style={{display:"flex",justifyContent:"space-between",alignItems:"baseline",marginBottom:6,flexWrap:"wrap",gap:6}}><SectionTitle style={{marginBottom:0}}>RESULT</SectionTitle><span style={{fontSize:10,color:"#7a7b82"}}>rms {sres.rms.toFixed(2)} tol · {sres.m} targets / {sres.n} free coords</span></div>
          <div style={{display:"flex",flexDirection:"column",gap:4}}>
            {sres.report.map(r=>{const T=TARGETS.find(x=>x.key===r.key);return <div key={r.key} style={{display:"flex",justifyContent:"space-between",alignItems:"center",background:PANEL,borderRadius:4,padding:"6px 9px",fontSize:11}}>
              <span style={{color:"#9a9ba2"}}>{T.label}</span>
              <span><span style={{color:"#7a7b82"}}>target {r.target}{T.unit} → </span><span style={{color:r.within?GREEN:"#f06868",fontWeight:700}}>{r.got==null?"—":r.got.toFixed(2)}{T.unit} {r.within?"OK":"miss"}</span></span></div>;})}
          </div>
          {sres.report.some(r=>!r.within)&&<div style={{fontSize:10,color:"#7a7b82",marginTop:8,lineHeight:1.6}}>
            {sres.m>sres.n/3?"More targets than freed points — expect a compromise. ":""}Targets marked “miss” weren’t reached: they conflict, or the freed points lack leverage (e.g. Ackermann is driven by the steering arm Ro, which is donor-locked in DW). Free more points in EDITOR, or relax a target.</div>}
        </div>)}
    </div>);
}

function GeoView({hp,type,locks={},view,sel,setSel,setHP}){
  const ref=useRef(null);const W=440,H=420,pad=46,keys=ORDER[type];
  const xs=keys.map(k=>hp[k][view.hx]),ys=keys.map(k=>hp[k][view.hy]);
  const span=Math.max(Math.max(...xs)-Math.min(...xs),Math.max(...ys)-Math.min(...ys),200)*1.18;
  const cxw=(Math.min(...xs)+Math.max(...xs))/2,cyw=(Math.min(...ys)+Math.max(...ys))/2,s=(Math.min(W,H)-2*pad)/span;
  const toS=(P)=>[W/2+(P[view.hx]-cxw)*s*view.fx,H/2-(P[view.hy]-cyw)*s*view.fy];
  const fromS=(sx,sy)=>[cxw+((sx-W/2)/(s*view.fx)),cyw-((sy-H/2)/(s*view.fy))];
  const drag=useRef(null);
  const onDown=(k)=>(e)=>{e.preventDefault();setSel(k);if(!locks[k])drag.current=k;};
  const onMove=useCallback((e)=>{if(!drag.current)return;const r=ref.current.getBoundingClientRect();const sx=(e.clientX-r.left)*(W/r.width),sy=(e.clientY-r.top)*(H/r.height);const [wx,wy]=fromS(sx,sy);const v=hp[drag.current].slice();v[view.hx]=Math.round(wx);v[view.hy]=Math.round(wy);setHP({...hp,[drag.current]:v});},[hp,view,setHP]);
  const onUp=()=>{drag.current=null;};
  const groundY=view.hy===2?H/2-(0-cyw)*s*view.fy:null;
  const axisPair=type==="dw"?["LBJ","UBJ"]:["LBJ","T"];
  return (
    <svg ref={ref} viewBox={`0 0 ${W} ${H}`} style={{width:"100%",background:PANEL,border:`1px solid ${GRID}`,borderRadius:8,touchAction:"none",display:"block"}} onPointerMove={onMove} onPointerUp={onUp} onPointerLeave={onUp}>
      <defs><pattern id="g" width="34" height="34" patternUnits="userSpaceOnUse"><path d="M34 0H0V34" fill="none" stroke={GRID} strokeWidth="1"/></pattern></defs>
      <rect width={W} height={H} fill="url(#g)"/>
      {groundY!=null&&groundY>0&&groundY<H&&(<g><line x1="0" y1={groundY} x2={W} y2={groundY} stroke="#3a3b42" strokeDasharray="5 5"/><text x={8} y={groundY-5} fill="#5a5b62" fontSize="11">ground</text></g>)}
      {LINKS[type].map(([a,b],i)=>{const A=toS(hp[a]),B=toS(hp[b]);return <line key={i} x1={A[0]} y1={A[1]} x2={B[0]} y2={B[1]} stroke="#4b4c54" strokeWidth="2.5"/>;})}
      {(()=>{const A=toS(hp[axisPair[0]]),B=toS(hp[axisPair[1]]);return <line x1={A[0]} y1={A[1]} x2={B[0]} y2={B[1]} stroke={ACCENT} strokeWidth="1.5" strokeDasharray="4 3" opacity="0.55"/>;})()}
      {(()=>{const c=toS(hp.WC),rr=310*s;if(view.name==="FRONT")return <ellipse cx={c[0]} cy={c[1]} rx={14} ry={rr} fill="none" stroke="#34353c" strokeWidth="2"/>;if(view.name==="SIDE")return <circle cx={c[0]} cy={c[1]} r={rr} fill="none" stroke="#34353c" strokeWidth="2"/>;return null;})()}
      {keys.map(k=>{const c=toS(hp[k]),on=sel===k,col=GRPCOL[PT[k].grp],lk=!!locks[k];return <g key={k} onPointerDown={onDown(k)} style={{cursor:lk?"default":"grab"}}>
        <circle cx={c[0]} cy={c[1]} r={on?16:14} fill="transparent"/>
        {lk&&<circle cx={c[0]} cy={c[1]} r={on?11:9} fill="none" stroke="#cfd0d6" strokeWidth="1" strokeDasharray="2 2"/>}
        <circle cx={c[0]} cy={c[1]} r={on?7:5} fill={col} stroke={on?"#fff":"#0d0e11"} strokeWidth={on?2:1.5}/>
        <text x={c[0]+10} y={c[1]+4} fill={on?"#fff":(lk?"#7a7b82":"#9a9ba2")} fontSize="13" fontWeight={on?700:400}>{k}</text></g>;})}
      <text x={W-8} y={H-8} fill="#5a5b62" fontSize="11" textAnchor="end">{view.xl} · {view.yl}</text>
    </svg>);
}

function ElevationView({title,el,cogH}){
  const W=460,H=320,pad=40,ht=el.ht;
  const yMin=-(ht+240),yMax=ht+240,zMin=-60,zMax=Math.max(cogH,820,...el.arms.flat().map(p=>p[1]))+70;
  const s=Math.min((W-2*pad)/(yMax-yMin),(H-2*pad)/(zMax-zMin)),ox=W/2,oz=H-pad+zMin*s;
  const P=(Y,Z)=>[ox+Y*s,oz-Z*s];const rc=el.rcH;
  return (
    <Panel title={title}>
      <svg viewBox={`0 0 ${W} ${H}`} style={svgStyle}>
        <Grid id={"ge"+title}/>
        <line x1="0" y1={P(0,0)[1]} x2={W} y2={P(0,0)[1]} stroke="#3a3b42" strokeDasharray="5 5"/>
        <line x1={ox} y1="0" x2={ox} y2={H} stroke="#3a3b42" strokeDasharray="4 6"/><text x={ox+4} y={14} fill="#5a5b62" fontSize="11">CL</text>
        {[1,-1].map(sgn=>{const b=P(sgn*ht,0),t=P(sgn*ht,620);return <line key={sgn} x1={b[0]} y1={b[1]} x2={t[0]} y2={t[1]} stroke="#5b6470" strokeWidth="7" strokeLinecap="round"/>;})}
        {rc!=null&&[1,-1].map(sgn=>{const a=P(sgn*ht,0),b=P(0,rc);return <line key={sgn} x1={a[0]} y1={a[1]} x2={b[0]} y2={b[1]} stroke={GREEN} strokeWidth="1.5" opacity="0.85"/>;})}
        {el.arms.map((seg,i)=>{const a=P(seg[0][0],seg[0][1]),b=P(seg[1][0],seg[1][1]);return <line key={i} x1={a[0]} y1={a[1]} x2={b[0]} y2={b[1]} stroke="#6b7480" strokeWidth="2.5"/>;})}
        {el.IC&&(()=>{const ic=P(el.IC[0],el.IC[1]);return (ic[0]>-40&&ic[0]<W+40&&ic[1]>-40&&ic[1]<H+40)?<g><circle cx={ic[0]} cy={ic[1]} r="3" fill="#8a8b92"/><text x={ic[0]+5} y={ic[1]} fill="#7a7b82" fontSize="10">IC</text></g>:null;})()}
        {rc!=null&&(()=>{const r=P(0,rc);return <g><circle cx={r[0]} cy={r[1]} r="5" fill={GREEN}/><text x={r[0]+7} y={r[1]+4} fill={GREEN} fontSize="12" fontWeight="700">RC {rc.toFixed(0)}</text></g>;})()}
        {(()=>{const c=P(0,cogH),r=rc!=null?P(0,rc):null;return <g>{r&&<line x1={c[0]} y1={c[1]} x2={r[0]} y2={r[1]} stroke={PINK} strokeWidth="1.5" strokeDasharray="4 3"/>}<circle cx={c[0]} cy={c[1]} r="5" fill={PINK}/><text x={c[0]+7} y={c[1]+4} fill={PINK} fontSize="12" fontWeight="700">CoG {cogH}</text></g>;})()}
      </svg>
    </Panel>);
}

function TopView({veh,ackS,ackD}){
  const W=460,H=460,pad=46,L=veh.wheelbase,fh=veh.ftrack/2,rh=veh.rtrack/2;
  const xMin=-360,xMax=L+340,yMax=Math.max(fh,rh)+260,yMin=-yMax;
  const s=Math.min((H-2*pad)/(xMax-xMin),(W-2*pad)/(yMax-yMin)),cx=W/2,by=H-pad;
  const P=(X,Y)=>[cx+Y*s,by-(X-xMin)*s];
  const rectPts=(X,Y)=>[[150,55],[150,-55],[-150,-55],[-150,55]].map(([dx,dy])=>P(X+dx,Y+dy).join(",")).join(" ");
  const wheels=[["RF",L,fh],["LF",L,-fh],["RR",0,rh],["LR",0,-rh]];
  const clip=(Kv,dir)=>{const out=[];if(Math.abs(dir[0])>1e-6){for(const X of [xMin,xMax]){const t=(X-Kv[0])/dir[0];out.push([X,Kv[1]+t*dir[1]]);}}else{for(const Y of [yMin,yMax]){const t=(Y-Kv[1])/dir[1];out.push([Kv[0]+t*dir[0],Y]);}}return out;};
  const sides=ackS?[{K:ackS.Kv,Ro:ackS.Rov,dir:ackS.dir,Y0:ackS.Y0},{K:[ackS.Kv[0],-ackS.Kv[1]],Ro:[ackS.Rov[0],-ackS.Rov[1]],dir:[ackS.dir[0],-ackS.dir[1]],Y0:ackS.Y0==null?null:-ackS.Y0}]:[];
  const conv=ackS&&ackS.Xconv!=null&&ackS.Xconv>xMin&&ackS.Xconv<xMax?ackS.Xconv:null;
  return (
    <Panel title="TOP-DOWN — steering-arm (Ackermann) construction">
      <svg viewBox={`0 0 ${W} ${H}`} style={svgStyle}>
        <Grid id="gt"/>
        <line x1={P(0,yMin)[0]} y1={P(0,yMin)[1]} x2={P(0,yMax)[0]} y2={P(0,yMax)[1]} stroke="#4b4c54" strokeDasharray="6 5"/>
        <line x1={P(L,yMin)[0]} y1={P(L,yMin)[1]} x2={P(L,yMax)[0]} y2={P(L,yMax)[1]} stroke="#2f3037" strokeDasharray="4 6"/>
        <line x1={cx} y1="0" x2={cx} y2={H} stroke="#2f3037" strokeDasharray="3 7"/>
        <text x={P(0,yMax)[0]+4} y={P(0,yMax)[1]-5} fill="#7a7b82" fontSize="10">rear axle (ideal target)</text>
        <text x={P(L,yMax)[0]+4} y={P(L,yMax)[1]-5} fill="#5a5b62" fontSize="10">front axle</text>
        {wheels.map(([n,X,Y])=>(<g key={n}><polygon points={rectPts(X,Y)} fill="#22242a" stroke="#4b515c" strokeWidth="1.5"/><text x={P(X,Y)[0]} y={P(X,Y)[1]+4} fill="#7a7b82" fontSize="10" textAnchor="middle">{n}</text></g>))}
        {sides.map((sd,k)=>{const cl=clip(sd.K,sd.dir),a=P(cl[0][0],cl[0][1]),b=P(cl[1][0],cl[1][1]),K=P(sd.K[0],sd.K[1]),Ro=P(sd.Ro[0],sd.Ro[1]);
          return <g key={k}><line x1={a[0]} y1={a[1]} x2={b[0]} y2={b[1]} stroke={ACCENT} strokeWidth="1.3" strokeDasharray="6 4" opacity="0.8"/>
            <line x1={K[0]} y1={K[1]} x2={Ro[0]} y2={Ro[1]} stroke={ACCENT} strokeWidth="3"/>
            <circle cx={K[0]} cy={K[1]} r="3.5" fill="#cfd0d6"/><circle cx={Ro[0]} cy={Ro[1]} r="4" fill={ACCENT}/>
            {sd.Y0!=null&&Math.abs(sd.Y0)<yMax&&(()=>{const x=P(0,sd.Y0);return <circle cx={x[0]} cy={x[1]} r="4" fill={CY}/>;})()}</g>;})}
        {sides[0]&&(()=>{const K=P(sides[0].K[0],sides[0].K[1]),Ro=P(sides[0].Ro[0],sides[0].Ro[1]);return <g><text x={K[0]-6} y={K[1]-6} fill="#cfd0d6" fontSize="9" textAnchor="end">kingpin</text><text x={Ro[0]+6} y={Ro[1]+3} fill={ACCENT} fontSize="9">arm joint</text></g>;})()}
        {(()=>{const c=P(0,0);return <g><circle cx={c[0]} cy={c[1]} r="8" fill="none" stroke={GREEN} strokeWidth="2"/><circle cx={c[0]} cy={c[1]} r="2.5" fill={GREEN}/><text x={c[0]+12} y={c[1]+4} fill={GREEN} fontSize="10" fontWeight="700">ideal</text></g>;})()}
        {conv!=null&&(()=>{const c=P(conv,0);return <g><circle cx={c[0]} cy={c[1]} r="5" fill={ackColor(ackS.pct)}/><text x={c[0]+9} y={c[1]-6} fill={ackColor(ackS.pct)} fontSize="10" fontWeight="700">converge</text></g>;})()}
        {(()=>{const c=P(L*veh.frontPct/100,0);return <g><circle cx={c[0]} cy={c[1]} r="5" fill={PINK}/><text x={c[0]+9} y={c[1]+4} fill={PINK} fontSize="11" fontWeight="700">CoG</text></g>;})()}
      </svg>
      <div style={{display:"flex",flexWrap:"wrap",gap:8,marginTop:8,fontSize:11}}>
        <Stat label="Geometric Ackermann" value={ackS&&ackS.pct!=null?ackS.pct.toFixed(0)+"%":"—"} color={ackColor(ackS&&ackS.pct)} target="100% = arms aim at rear-axle centre"/>
        <Stat label="Arm line vs rear-axle ⌀" value={ackS&&ackS.Y0!=null?ackS.Y0.toFixed(0)+" mm":"—"} color={ackColor(ackS&&ackS.pct)} target="0 mm = through centre"/>
        <Stat label="Dynamic @ steer" value={ackD!=null?ackD.toFixed(0)+"%":"steer to read"} color={ackColor(ackD)} target="toe-out on turns vs ideal"/>
      </div>
      <div style={{fontSize:10,color:"#7a7b82",marginTop:6,lineHeight:1.6}}>
        {ackS&&ackS.pct!=null&&(ackS.pct<0?"Arms diverge rearward → anti-Ackermann. Move the tie-rod outer (Ro) so the arm aims behind the kingpin toward the rear-axle centre.":ackS.pct<70?"Under-Ackermann (toward parallel steer).":ackS.pct>130?"Over-Ackermann (inboard of rear-axle centre).":"Close to geometric Ackermann.")}
      </div>
    </Panel>);
}
const Stat=({label,value,color,target})=>(<div style={{flex:"1 1 150px",minWidth:140,background:"#101116",border:`1px solid ${GRID}`,borderRadius:6,padding:"7px 9px"}}>
  <div style={{fontSize:9,color:"#7a7b82"}}>{label}</div><div style={{fontSize:15,fontWeight:700,color}}>{value}</div><div style={{fontSize:8,color:"#5a5b62"}}>{target}</div></div>);

function SideView({mode,veh,rcF,rcR,icF,icR,adF,asR}){
  const W=460,H=280,pad=42,L=veh.wheelbase,r=310;
  const xMin=-360,xMax=L+360,zMax=Math.max(veh.cogH,rcF||0,rcR||0,700)+80,zMin=-70;
  const s=Math.min((W-2*pad)/(xMax-xMin),(H-2*pad)/(zMax-zMin)),ox=pad-xMin*s,oz=H-pad+zMin*s;
  const P=(X,Z)=>[ox+X*s,oz-Z*s],cogX=L*veh.frontPct/100;
  const ray=(from,IC,len)=>{if(!IC)return null;const d=[IC[0]-from[0],IC[1]-from[1]],n=Math.hypot(d[0],d[1])||1;return [from[0]+d[0]/n*len,from[1]+d[1]/n*len];};
  return (
    <Panel title={mode==="rollaxis"?"SIDE VIEW — roll axis":"SIDE VIEW — anti-dive / anti-squat"}>
      <svg viewBox={`0 0 ${W} ${H}`} style={svgStyle}>
        <Grid id={"gs"+mode}/>
        <line x1="0" y1={P(0,0)[1]} x2={W} y2={P(0,0)[1]} stroke="#3a3b42" strokeDasharray="5 5"/>
        {[[0,"REAR"],[L,"FRONT"]].map(([X,t])=>{const c=P(X,r);return <g key={t}><circle cx={c[0]} cy={c[1]} r={r*s} fill="none" stroke="#5b6470" strokeWidth="2"/><text x={c[0]} y={P(0,0)[1]+15} fill="#7a7b82" fontSize="10" textAnchor="middle">{t}</text></g>;})}
        {mode==="rollaxis"?(rcF==null||rcR==null?<text x={W/2} y={H/2} fill="#7a7b82" fontSize="11" textAnchor="middle">roll centres undefined</text>:(()=>{
          const A=P(0,rcR),B=P(L,rcF),zc=rcR+(rcF-rcR)*(cogX/L),cg=P(cogX,veh.cogH),ax=P(cogX,zc),ang=Math.atan2(rcF-rcR,L)*180/Math.PI;
          return <g><line x1={A[0]} y1={A[1]} x2={B[0]} y2={B[1]} stroke={GREEN} strokeWidth="2"/>
            <circle cx={A[0]} cy={A[1]} r="5" fill={GREEN}/><circle cx={B[0]} cy={B[1]} r="5" fill={GREEN}/>
            <text x={A[0]} y={A[1]-8} fill={GREEN} fontSize="10" textAnchor="middle">RC {rcR.toFixed(0)}</text><text x={B[0]} y={B[1]-8} fill={GREEN} fontSize="10" textAnchor="middle">RC {rcF.toFixed(0)}</text>
            <line x1={cg[0]} y1={cg[1]} x2={ax[0]} y2={ax[1]} stroke={PINK} strokeWidth="1.5" strokeDasharray="4 3"/>
            <circle cx={cg[0]} cy={cg[1]} r="5" fill={PINK}/><text x={cg[0]+8} y={cg[1]+4} fill={PINK} fontSize="11" fontWeight="700">CoG</text>
            <text x={(cg[0]+ax[0])/2+8} y={(cg[1]+ax[1])/2} fill={PINK} fontSize="10">arm {(veh.cogH-zc).toFixed(0)}</text>
            <text x={W-8} y={18} fill={GREEN} fontSize="11" textAnchor="end" fontWeight="700">roll axis {ang.toFixed(1)}°</text></g>;})()
        ):(()=>{const eF=ray([L,0],icF,L*0.5),eR=ray([0,r],icR,L*0.5);return <g>
          {eF&&(()=>{const a=P(L,0),b=P(eF[0],eF[1]);return <g><line x1={a[0]} y1={a[1]} x2={b[0]} y2={b[1]} stroke={ACCENT} strokeWidth="2"/><circle cx={a[0]} cy={a[1]} r="4" fill={ACCENT}/>
            <text x={P(L,r)[0]} y={P(L,2*r)[1]} fill={ACCENT} fontSize="12" fontWeight="700" textAnchor="middle">anti-dive {adF==null?"—":adF.toFixed(0)+"%"}</text>
            <text x={P(L,r)[0]} y={P(L,2*r)[1]+13} fill="#7a7b82" fontSize="9" textAnchor="middle">@ contact patch</text></g>;})()}
          {eR&&(()=>{const a=P(0,r),b=P(eR[0],eR[1]);return <g><line x1={a[0]} y1={a[1]} x2={b[0]} y2={b[1]} stroke={CY} strokeWidth="2"/><circle cx={a[0]} cy={a[1]} r="4" fill={CY}/>
            <text x={P(0,r)[0]} y={P(0,2*r)[1]} fill={CY} fontSize="12" fontWeight="700" textAnchor="middle">anti-squat {asR==null?"—":asR.toFixed(0)+"%"}</text>
            <text x={P(0,r)[0]} y={P(0,2*r)[1]+13} fill="#7a7b82" fontSize="9" textAnchor="middle">@ wheel centre</text></g>;})()}
          <text x={W-8} y={H-8} fill="#5a5b62" fontSize="9" textAnchor="end">rays → side-view IC · brake bias {veh.brakeBiasF}%F</text></g>;})()}
      </svg>
    </Panel>);
}

const Grid=({id})=>(<><defs><pattern id={id} width="34" height="34" patternUnits="userSpaceOnUse"><path d="M34 0H0V34" fill="none" stroke={GRID} strokeWidth="1"/></pattern></defs><rect width="100%" height="100%" fill={`url(#${id})`}/></>);
const Panel=({title,children})=>(<div style={{background:PANEL,border:`1px solid ${GRID}`,borderRadius:8,padding:8}}><div style={{fontSize:11,color:"#bcbdc4",fontWeight:700,marginBottom:4}}>{title}</div>{children}</div>);
const svgStyle={width:"100%",display:"block",background:"#101116",borderRadius:6};
function Plot({title,data,y,unit,color}){
  return (<div style={{background:PANEL,border:`1px solid ${GRID}`,borderRadius:8,padding:"10px 8px 4px"}}>
    <div style={{fontSize:10,color:"#9a9ba2",fontWeight:700,marginLeft:8,marginBottom:4}}>{title} <span style={{color:"#5a5b62"}}>({unit})</span></div>
    <ResponsiveContainer width="100%" height={160}><LineChart data={data} margin={{top:4,right:14,left:-16,bottom:0}}>
      <CartesianGrid stroke={GRID} strokeDasharray="2 4"/><XAxis dataKey="travel" tick={{fontSize:9,fill:"#7a7b82"}} stroke={GRID}/><YAxis tick={{fontSize:9,fill:"#7a7b82"}} stroke={GRID} width={42}/>
      <Tooltip contentStyle={{background:"#1b1c21",border:`1px solid ${GRID}`,fontSize:11,borderRadius:6}} labelStyle={{color:"#9a9ba2"}}/>
      <ReferenceLine x={0} stroke="#4b4c54"/><ReferenceLine y={0} stroke="#4b4c54"/>
      <Line type="monotone" dataKey={y} stroke={color} dot={false} strokeWidth={2} isAnimationActive={false}/></LineChart></ResponsiveContainer></div>);
}
function Metrics({rows}){return <div style={{display:"grid",gridTemplateColumns:"repeat(auto-fit,minmax(130px,1fr))",gap:6}}>
  {rows.map(([l,val,u])=>(<div key={l} style={{display:"flex",justifyContent:"space-between",padding:"7px 9px",background:PANEL,borderRadius:4,fontSize:11}}>
    <span style={{color:"#9a9ba2"}}>{l}</span><span style={{color:val==null?"#5a5b62":ACCENT,fontWeight:700}}>{val==null?"—":val.toFixed(2)} <span style={{color:"#5a5b62"}}>{u}</span></span></div>))}</div>;}
const SectionTitle=({children,style})=>(<div style={{fontFamily:"'Archivo',sans-serif",fontWeight:800,fontSize:12,letterSpacing:"0.08em",color:"#bcbdc4",marginBottom:8,...style}}>{children}</div>);
const fmt=(x)=>x==null?"—":x.toFixed(0);
const inp={width:"100%",background:"#0d0e11",border:`1px solid ${GRID}`,color:"#e7e7ea",borderRadius:3};
const tabBtn=(on)=>({background:on?ACCENT:"transparent",color:on?"#0d0e11":"#9a9ba2",border:`1px solid ${on?ACCENT:GRID}`,borderRadius:6,padding:"9px 12px",fontSize:11,fontWeight:700,cursor:"pointer",fontFamily:"'JetBrains Mono',monospace"});
const tabBig=(on)=>({...tabBtn(on),background:on?"#2a2c33":"transparent",color:on?"#fff":"#9a9ba2",border:`1px solid ${on?"#4a4b52":GRID}`,padding:"11px 12px",fontSize:12});
const btn={background:"transparent",color:"#bcbdc4",border:`1px solid ${GRID}`,borderRadius:6,padding:"9px 11px",fontSize:11,fontWeight:700,cursor:"pointer",fontFamily:"'JetBrains Mono',monospace"};
function clone(o){return JSON.parse(JSON.stringify(o));}
