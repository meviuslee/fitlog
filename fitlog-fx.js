/* 프로틴마왕 · 기능성 운동 3D 사람 모형 엔진 (WebGL 레이마칭)
   좌표: x=앞(사람이 보는 방향), y=위, z=사람의 오른쪽(카메라 쪽). 바닥 y=0, 단위 m.
   자세 P = {
     p:[x,y,z] 골반 위치(바닥 고정이 높이를 자동 보정), o:[yaw,pitch,roll] 골반 방향(pitch+ = 앞으로 숙임/엎드림, -90=누움),
     s:[굽힘,옆굽힘(+오른쪽),비틀기(+왼쪽)] 척추, n:[끄덕(+아래),돌리기] 머리,
     lr/ll:[고관절 굽힘, 벌림, 안쪽회전, 무릎 굽힘, 발목(+발끝 올림)] 오른/왼 다리,
     ar/al:[어깨 굽힘(+앞으로 올림), 벌림, 안쪽회전, 팔꿈치 굽힘] 오른/왼 팔,
     er/el:[올림, 내밈](cm) 날개뼈,
     ik:{lr:[x,z]|[x,y,z,뒤꿈치각], ar:[x,z]|[x,y,z]} 손발 고정 위치(무릎·팔꿈치 자동)
   } */
(function(){
'use strict';
const D=Math.PI/180;
const add=(a,b)=>[a[0]+b[0],a[1]+b[1],a[2]+b[2]],sub=(a,b)=>[a[0]-b[0],a[1]-b[1],a[2]-b[2]],mul=(a,s)=>[a[0]*s,a[1]*s,a[2]*s];
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2],len=a=>Math.hypot(a[0],a[1],a[2]),nrm=a=>{const l=len(a)||1;return [a[0]/l,a[1]/l,a[2]/l]};
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
/* 3x3 행렬 = 열 벡터 3개 [X,Y,Z] */
const mv=(M,v)=>[M[0][0]*v[0]+M[1][0]*v[1]+M[2][0]*v[2],M[0][1]*v[0]+M[1][1]*v[1]+M[2][1]*v[2],M[0][2]*v[0]+M[1][2]*v[1]+M[2][2]*v[2]];
const mm=(A,B)=>B.map(c=>mv(A,c));
const RX=a=>{const c=Math.cos(a*D),s=Math.sin(a*D);return [[1,0,0],[0,c,s],[0,-s,c]]};
const RY=a=>{const c=Math.cos(a*D),s=Math.sin(a*D);return [[c,0,-s],[0,1,0],[s,0,c]]};
const RZ=a=>{const c=Math.cos(a*D),s=Math.sin(a*D);return [[c,s,0],[-s,c,0],[0,0,1]]};
const M3=(...m)=>m.reduce((A,B)=>mm(A,B));
const BD={hipY:-.075,hipW:.088,th:.43,sh:.42,aH:.078,sp1:.12,shY:.225,shX:-.02,shZ:.172,ua:.285,fa:.255,hand:.085};

/* 두 마디 IK: 뿌리 → 목표, pole 방향으로 가운데 관절이 나감 */
function ik2(o,T,a,b,pole){let d=sub(T,o),L=len(d);const dir=nrm(d);L=Math.max(Math.abs(a-b)+1e-3,Math.min(L,a+b-1e-4));
 let pp=sub(pole,mul(dir,dot(pole,dir)));if(len(pp)<1e-5)pp=Math.abs(dir[1])<.9?[0,1,0]:[1,0,0],pp=sub(pp,mul(dir,dot(pp,dir)));pp=nrm(pp);
 const x=(a*a+L*L-b*b)/(2*L),h=Math.sqrt(Math.max(0,a*a-x*x));return [add(add(o,mul(dir,x)),mul(pp,h)),add(o,mul(dir,L))]}
const frameFrom=(top,bot,pole)=>{const Y=nrm(sub(top,bot));let X=sub(pole,mul(Y,dot(pole,Y)));if(len(X)<1e-5)X=Math.abs(Y[0])<.9?[1,0,0]:[0,0,1],X=sub(X,mul(Y,dot(X,Y)));X=nrm(X);return [X,Y,cross(X,Y)]};
const horiz=v=>[v[0],0,v[2]];

function rig(P){
 const IK=P.ik||{};
 if(!P._pre&&Object.values(IK).some(T=>T&&(T.mix||typeof T.at==='string'||typeof T[0]==='string'))){const R0=rig(Object.assign({},P,{ik:{},_pre:1}));P=Object.assign({},P,{_pre:R0.pts})}
 const o=P.o||[0,0,0],sp=P.s||[0,0,0],nk=P.n||[0,0],p0=P.p||[0,1,0];
 const Mp=M3(RY(o[0]),RZ(-o[1]),RX(o[2]));
 const half=M3(RZ(-sp[0]/2),RX(sp[1]/2),RY(sp[2]/2));
 const M1=mm(Mp,half),Mc=mm(M1,half);
 const waist=add(p0,mv(M1,[0,BD.sp1,0])),chestC=add(waist,mv(Mc,[.005,.125,0])),neck0=add(waist,mv(Mc,[-.012,.262,0]));
 const Mh=M3(Mc,RZ(-nk[0]),RY(nk[1])),headC=add(neck0,mv(Mh,[.022,.16,0]));
 const F={pel:[p0,Mp],abd:[waist,M1],chest:[waist,Mc],head:[headC,Mh]},pts={},segs=[];
 /* 손발 목표: [x,z] 바닥 / [x,y,z] / ['기준점이름',dx,dz(,y)] */
 const pre=P._pre;
 const tgt=(T,fy)=>{if(T.mix){const a=tgt(T.mix[0],fy),b=tgt(T.mix[1],fy),k=T.mix[2];return a.map((v,i)=>v+(b[i]-v)*k)}if(typeof T.at==='string')return add(pre[T.at],T.d);if(typeof T[0]==='string'){const b=pre[T[0]];return [b[0]+T[1],T[3]===undefined?fy:T[3],b[2]+T[2]]}return T.length===2?[T[0],fy,T[1]]:T.slice(0,3)};
 const fpOf=T=>T.mix?fpOf(T.mix[0])*(1-T.mix[2])+fpOf(T.mix[1])*T.mix[2]:typeof T.at==='string'?(T.fp||0):typeof T[0]==='string'?(T[4]||0):(T.length>3?T[3]:0);
 const front=(a,b,c,fb)=>{const t=nrm(sub(b,a)),s=nrm(sub(c,b)),o=sub(s,mul(t,dot(s,t)));return len(o)>.06?nrm(mul(o,-1)):fb};
 const leg=side=>{const sg=side==='r'?1:-1,A=P['l'+side]||[0,0,0,0,0],T=IK['l'+side];
  const hip=add(p0,mv(Mp,[0,BD.hipY,sg*BD.hipW]));let knee,ank,Mf,pole;
  if(!Array.isArray(A)){/* 방향 지정 {t:허벅지,s:정강이,f:발끝}(월드) */
   const t=nrm(A.t),s=nrm(A.s);knee=add(hip,mul(t,BD.th));ank=add(knee,mul(s,BD.sh));pole=front(hip,knee,ank,mv(Mp,[1,0,0]));
   let u;if(A.f)u=nrm(A.f);else{/* 발끝 기본 방향: 허벅지를 정강이에 수직으로 투영(무릎이 향하는 쪽) → 가능하면 발바닥을 평평하게 */let ft=sub(t,mul(s,dot(t,s)));if(len(ft)<.15){const fw=mv(Mp,[1,0,0]);ft=sub(fw,mul(s,dot(fw,s)))}if(len(ft)<.15)ft=sub([0,1,0],mul(s,-s[1]));u=nrm(ft);const h=horiz(u);if(len(h)>.3){const uf=nrm(h),c=dot(uf,mul(s,-1));if(c<=.5&&c>=-.77)u=uf}}const up=mul(s,-1);let n=sub(up,mul(u,dot(up,u)));n=len(n)>.05?nrm(n):[0,1,0];Mf=[u,n,cross(u,n)]}
  else{const Mt=M3(Mp,RZ(A[0]),RX(-sg*A[1]),RY(sg*A[2])),Ms=mm(Mt,RZ(-A[3]));
   knee=add(hip,mv(Mt,[0,-BD.th,0]));ank=add(knee,mv(Ms,[0,-BD.sh,0]));Mf=mm(Ms,RZ(A[4]||0));pole=mv(Mt,[1,0,0]);
   if(T){[knee,ank]=ik2(hip,tgt(T,BD.aH),BD.th,BD.sh,pole);
    /* 정강이 앞쪽 = 허벅지 방향에서 정강이 성분을 뺀 것 → 발끝 방향 */
    const tt=nrm(sub(knee,hip)),sd=nrm(sub(ank,knee)),so=sub(tt,mul(sd,dot(tt,sd)));let f=len(so)>.08?horiz(so):[0,0,0];if(len(f)<.25)f=horiz(pole);if(len(f)<.25)f=horiz(mv(Mp,[1,0,0]));if(len(f)<.25)f=horiz(mv(Mp,[0,1,0]));f=nrm(f);
    const fp=fpOf(T)*D,u=nrm(add(mul(f,Math.cos(fp)),[0,-Math.sin(fp),0])),n=nrm(add([0,Math.cos(fp),0],mul(f,Math.sin(fp))));Mf=[u,n,cross(u,n)];pole=front(hip,knee,ank,pole)}}
  const u=Mf[0],n=Mf[1];let heel=add(add(ank,mul(u,-.045)),mul(n,-.042)),toe=add(add(ank,mul(u,.15)),mul(n,-.05));
  /* 바닥 보호: 발·무릎이 바닥을 뚫으면 바닥 위로 끌어올림(무릎은 자동으로 굽음) */
  if(P._cl){const need=(P._fl&&P._fl[side])||0,low=Math.min(heel[1]-.036-need,toe[1]-.027-need,ank[1]-.037-need,knee[1]-.058);/* need: 발을 옮기는 중이면 그만큼 들어 올림 */
   if(low<-.004){let fu=horiz(u);if(len(fu)<.2)fu=horiz(pole);if(len(fu)<.2)fu=horiz(mv(Mp,[1,0,0]));fu=nrm(fu);
    if(knee[1]-.058<-.004&&hip[1]>.1){/* 무릎이 바닥을 뚫음 → 무릎을 바닥에 대고 정강이를 바닥에 눕힘 */
     knee=[knee[0],.058,knee[2]];const d=sub(knee,hip);knee=add(hip,mul(nrm(d),BD.th));if(knee[1]<.058)knee[1]=.058;
     let sd=horiz(sub(ank,knee));if(len(sd)<.05)sd=mul(fu,-1);sd=nrm(sd);ank=add(knee,mul(sd,BD.sh));ank[1]=Math.max(.05,ank[1]);
     heel=add(add(ank,mul(u,-.045)),mul(n,-.042));toe=add(add(ank,mul(u,.15)),mul(n,-.05));const l2=Math.min(heel[1]-.036,toe[1]-.027);if(l2<0){heel[1]-=l2;toe[1]-=l2}}
    else{/* 발이 바닥을 뚫음 → 발을 바닥에 평평하게 딛고 무릎을 굽힘 */
     let a2=[ank[0],BD.aH+need,ank[2]];const d0=sub(a2,hip);
     if(len(d0)<.32&&Math.abs(d0[1])<.32){const hz=horiz(d0),need=Math.sqrt(.32*.32-d0[1]*d0[1]),dir=len(hz)>.01?nrm(hz):fu;a2=[hip[0]+dir[0]*need,a2[1],hip[2]+dir[2]*need]}
     [knee,ank]=ik2(hip,a2,BD.th,BD.sh,pole);
     const nu=[0,1,0];heel=add(add(ank,mul(fu,-.045)),mul(nu,-.042));toe=add(add(ank,mul(fu,.15)),mul(nu,-.05));
     const l2=Math.min(heel[1]-.036,toe[1]-.027);if(l2<0){heel[1]-=l2;toe[1]-=l2;ank=[ank[0],ank[1]-l2,ank[2]]}}}}
  Object.assign(pts,{['hip'+side]:hip,['knee'+side]:knee,['ank'+side]:ank,['heel'+side]:heel,['toe'+side]:toe});
  F['th'+side]=[hip,frameFrom(hip,knee,pole)];F['sh'+side]=[knee,frameFrom(knee,ank,pole)];
  segs.push([hip,knee,.088,.058],[knee,ank,.058,.037],[heel,toe,.036,.027])};
 const arm=side=>{const sg=side==='r'?1:-1,A=P['a'+side]||[0,0,0,0],E=P['e'+side]||[0,0],T=IK['a'+side];
  const sh=add(waist,mv(Mc,[BD.shX+E[1]/100,BD.shY+E[0]/100,sg*BD.shZ]));let el,wr,hd,pole;
  if(!Array.isArray(A)){/* 방향 지정 {u:위팔,f:아래팔,h:손}(월드) */
   const u=nrm(A.u),f=nrm(A.f||A.u);el=add(sh,mul(u,BD.ua));wr=add(el,mul(f,BD.fa));hd=nrm(A.h||f);pole=front(sh,el,wr,mv(Mc,[-1,0,0]));pole=mul(pole,1)}
  else{const Mu=M3(Mc,RZ(A[0]),RX(-sg*A[1]),RY(sg*A[2])),Mfa=mm(Mu,RZ(A[3]));pole=mv(Mu,[-1,0,0]);
   el=add(sh,mv(Mu,[0,-BD.ua,0]));wr=add(el,mv(Mfa,[0,-BD.fa,0]));hd=nrm(mv(Mfa,[0,-1,0]));
   if(T){const flOf=T=>T.mix?flOf(T.mix[T.mix[2]<.5?0:1]):typeof T.at==='string'?false:typeof T[0]==='string'?T[3]===undefined:T.length===2,fl=flOf(T);[el,wr]=ik2(sh,tgt(T,.035),BD.ua,BD.fa,pole);hd=nrm(sub(wr,el));
    if(fl){let h=horiz(hd);if(len(h)<.5)h=horiz(mv(Mp,[0,1,0]));if(len(h)<.3)h=horiz(mv(Mp,[1,0,0]));hd=nrm(h)}}}
  /* 짚은 손 고정: 바닥을 짚은 손은 미끄러지지 않음(옮길 땐 살짝 들어서 이동) */
  if(P._hp&&P._hp[side]){const t=P._hp[side];if(len(sub(t,sh))<BD.ua+BD.fa-.005){[el,wr]=ik2(sh,t,BD.ua,BD.fa,pole);let h=horiz(sub(wr,el));if(len(h)<.05)h=horiz(mv(Mc,[1,0,0]));hd=nrm(h)}}
  let tip=add(wr,mul(hd,BD.hand));
  /* 바닥 보호: 팔이 바닥을 뚫으면 손을 바닥 위에 내려놓듯 다시 맞춤 */
  if(P._cl&&Math.min(el[1]-.04,wr[1]-.031,tip[1]-.025)<-.004){
   let t=[wr[0],.033,wr[2]];if(len(horiz(sub(t,sh)))<.12){const h=horiz(sub(wr,sh));const hh=len(h)>.02?nrm(h):nrm(horiz(mv(Mc,[1,0,0])));t=add([sh[0],.033,sh[2]],mul(hh,.3))}
   [el,wr]=ik2(sh,t,BD.ua,BD.fa,pole);
   if(el[1]<.042){el=[el[0],.042,el[2]];const d=horiz(sub(wr,el));wr=add(el,mul(len(d)>.02?nrm(d):nrm(horiz(sub(el,sh))),BD.fa));wr[1]=.033}
   let h=horiz(sub(wr,el));if(len(h)<.05)h=horiz(mv(Mc,[1,0,0]));hd=nrm(h);tip=add(wr,mul(hd,BD.hand))}
  Object.assign(pts,{['sh'+side]:sh,['elb'+side]:el,['wr'+side]:wr,['hand'+side]:tip});
  F['ua'+side]=[sh,frameFrom(sh,el,pole)];F['fa'+side]=[el,frameFrom(el,wr,pole)];
  segs.push([sh,el,.05,.04],[el,wr,.04,.029],[wr,tip,.031,.025])};
 leg('r');leg('l');arm('r');arm('l');
 const nt=add(neck0,mv(Mh,[0,.09,0]));
 segs.push([neck0,nt,.05,.046],[pts.shr,add(pts.shr,[0,1e-4,0]),.056,.055],[pts.shl,add(pts.shl,[0,1e-4,0]),.056,.055],
  [add(headC,mv(Mh,[.088,-.012,0])),add(headC,mv(Mh,[.1,-.03,0])),.018,.016],[[0,-50,0],[0,-50.001,0],.001,.001]);
 const ells=[[add(p0,mv(Mp,[-.012,-.03,0])),Mp,[.108,.118,.16]],[waist,M1,[.097,.12,.138]],[chestC,Mc,[.112,.158,.168]],[headC,Mh,[.102,.118,.088]]];
 Object.assign(pts,{pel:p0,waist,chest:chestC,neck:neck0,head:headC});
 return {segs,ells,pts,F}}

/* 바닥 고정: 가장 낮은 점이 y=0에 닿게 */
const ellMinY=e=>{const [c,M,r]=e;return c[1]-Math.sqrt((M[0][1]*r[0])**2+(M[1][1]*r[1])**2+(M[2][1]*r[2])**2)};
function minY(R){let m=1e9;R.segs.slice(0,16).forEach((s,j)=>{if(j>=6&&j<=11)return;/* 팔은 받침으로 쓰지 않음 */m=Math.min(m,s[0][1]-s[2],s[1][1]-s[3])});for(const e of R.ells)m=Math.min(m,ellMinY(e));return m}
function minYof(R,names){let m=1e9;for(const n of names){if(n==='seat'){m=Math.min(m,ellMinY(R.ells[0]));continue}if(n==='back'){m=Math.min(m,ellMinY(R.ells[2]));continue}if(n==='head'){m=Math.min(m,ellMinY(R.ells[3]));continue}const p=R.pts[n];m=Math.min(m,p[1]-(/^(toe|heel)/.test(n)?.027:/^(knee)/.test(n)?.055:/^(hand|wr)/.test(n)?.028:/^elb/.test(n)?.04:/^sh[rl]$/.test(n)?.06:.1))}return m}
function groundQ(Q,gr,lift){let R=rig(Q);lift=lift||0;
 for(let i=0;i<4;i++){const m=gr?minYof(R,gr):minY(R);const dy=-(m-lift);if(Math.abs(dy)<1e-4)break;const p=Q.p||[0,1,0];Q=Object.assign({},Q,{p:[p[0],p[1]+dy,p[2]]});R=rig(Q)}
 return [Q,R]}
function solve(E,P){let Q=P,R=rig(Q);
 if(E.gl===false||P.gl===false)return R;
 Q=Object.assign({},P,{_cl:1});
 /* 발 옮기기: 앞뒤 키프레임에서 발 위치가 다르면 옮기는 동안 발을 살짝 들어 바닥에 끌리지 않게 */
 if(P._seg&&!P._nohp&&E.f&&P._seg[0]!==P._seg[1]){const K=footKeys(E),[a,b,u]=P._seg,fl={};let any=0;for(const s of ['r','l']){const A=K[a][s],B=K[b][s],d=Math.hypot(B[0]-A[0],B[1]-A[1]);if(d>.08&&(A[2]||B[2])){fl[s]=Math.sin(Math.PI*mj(cl((u-.06)/.94)))*Math.min(.12,.35*d);any=1}}if(any)Q._fl=fl}
 /* 받치는 곳이 바뀌는 구간(예: 엉덩이→무릎)은 두 높이를 부드럽게 섞음(순간이동 방지) */
 let ga=P.gr||E.gr,gb=null,kb=0;
 if(P._seg&&E.f&&P._seg[0]!==P._seg[1]){const A=E.f[P._seg[0]].gr||E.gr,B=E.f[P._seg[1]].gr||E.gr;if(JSON.stringify(A)!==JSON.stringify(B)){ga=A;gb=B;kb=mj(cl(P._seg[2]))}}
 const KY=gb?keyY(E):null,ya=gb?KY[P._seg[0]]:0,yb=gb?KY[P._seg[1]]:0;
 const G=Q=>{if(!gb)return groundQ(Q,ga,P.lift);const p0=Q.p||[0,1,0];let Q2=Object.assign({},Q,{p:[p0[0],ya+(yb-ya)*kb,p0[2]]}),R2=rig(Q2);
  for(let i=0;i<3;i++){const m=minY(R2);if(Math.abs(m)<1e-4)break;Q2=Object.assign({},Q2,{p:[Q2.p[0],Q2.p[1]-m,Q2.p[2]]});R2=rig(Q2)}return [Q2,R2]};
 [Q,R]=G(Q);
 /* 고정점: 바닥에 닿아 체중을 받치는 곳(무릎·발·엉덩이)은 미끄러지지 않고 제자리 → 몸이 그 위에서 움직임 */
 const pin=E.pin===false||P._nopin?null:pinOf(E);
 if(pin)for(let i=0;i<2;i++){const h=pinH(R,pin.n);const w=Math.max(0,Math.min(1,1-(h-.012)/.04));if(w<=0)break;const c=pinP(R,pin.n);
  const dx=(pin.at[0]-c[0])*w,dz=(pin.at[1]-c[2])*w;if(Math.hypot(dx,dz)<1e-4)break;const p=Q.p||[0,1,0];Q=Object.assign({},Q,{p:[p[0]+dx,p[1],p[2]+dz]});R=rig(Q);const m=minY(R);if(m<-1e-3){Q=Object.assign({},Q,{p:[Q.p[0],Q.p[1]-m,Q.p[2]]});R=rig(Q)}}
 /* 짚은 손: 앞뒤 키프레임 모두 바닥을 짚고 있으면 그 사이에도 손을 바닥에 고정(위치가 바뀌면 살짝 들어 옮김) */
 if(P._seg&&!P._nohp&&E.hpin!==false&&E.f){const K=handKeys(E),[a,b,u]=P._seg,hp={};let any=0;
  for(const s of ['r','l']){const A=K[a]&&K[a][s],B=K[b]&&K[b][s];if(!A||!B)continue;const k=mj(cl(u)),d=Math.hypot(B[0]-A[0],B[1]-A[1]);
   hp[s]=[A[0]+(B[0]-A[0])*k,.033+(d>.04?Math.sin(Math.PI*k)*Math.min(.09,.45*d):0),A[1]+(B[1]-A[1])*k];any=1}
  if(any){Q=Object.assign({},Q,{_hp:hp});R=rig(Q)}}
 return R}
function keyY(E){if(E._ky)return E._ky;E._ky=E.f.map(f=>(groundQ(Object.assign({},f,{_cl:1}),f.gr||E.gr,f.lift)[0].p||[0,1,0])[1]);return E._ky}
function footKeys(E){if(E._fk)return E._fk;E._fk=E.f.map(f=>{const R=solve(E,Object.assign({},f,{_nohp:1})),o={};for(const s of ['r','l']){const a=R.pts['ank'+s],lo=Math.min(R.pts['heel'+s][1]-.036,R.pts['toe'+s][1]-.027);o[s]=[a[0],a[2],lo<.02]}return o});return E._fk}
function handKeys(E){if(E._hk)return E._hk;E._hk=[];
 E._hk=E.f.map(f=>{const R=solve(E,Object.assign({},f,{_nohp:1})),o={};for(const s of ['r','l']){const w=R.pts['wr'+s];if(w[1]-.031<.025)o[s]=[w[0],w[2]]}return o});return E._hk}
const PIN_R={kneer:.058,kneel:.058,heelr:.036,heell:.036,toer:.027,toel:.027,handr:.03,handl:.03};
function pinP(R,n){return n==='seat'?R.ells[0][0]:R.pts[n]}
function pinH(R,n){return n==='seat'?ellMinY(R.ells[0]):R.pts[n][1]-PIN_R[n]}
function pinOf(E){if(E._pin!==undefined)return E._pin;E._pin=null;if(!E.f||E.box||E.anim)return null;
 const tl=E._tl||(E._tl=timeline(E)),N=40,cnt={},first={},order=['kneer','kneel','seat','heelr','heell','toer','toel'];
 for(let i=0;i<N;i++){const R=solve(Object.assign({},E,{pin:false}),Object.assign(poseAt(E,tl.T*i/N),{_nohp:1}));for(const n of order){if(pinH(R,n)<.012){cnt[n]=(cnt[n]||0)+1;if(!first[n]){const c=pinP(R,n);first[n]=[c[0],c[2]]}}}}
 let best=null;for(const n of order)if((cnt[n]||0)>=N*.6&&(!best||cnt[n]>cnt[best]+N*.1))best=n;
 if(best)E._pin={n:best,at:first[best]};return E._pin}

/* ── 키프레임 보간 (최소 저크 곡선 + 팔다리 약간 늦게) ── */
const mj=t=>t*t*t*(t*(t*6-15)+10),cl=t=>Math.max(0,Math.min(1,t));
const LIMB=new Set(['lr','ll','ar','al','er','el','ik','ball']);
function mixv(a,b,k){if(a===undefined)return b;if(b===undefined)return a;
 if(typeof a==='number')return a+(b-a)*k;
 if(Array.isArray(a)){if(typeof a[0]!=='number'&&typeof a[0]!=='undefined')return k<.5?a:b;const n=Math.max(a.length,b.length),r=[];for(let i=0;i<n;i++){const x=a[i]===undefined?b[i]:a[i],y=b[i]===undefined?a[i]:b[i];r.push(x+(y-x)*k)}return r}
 if(typeof a==='object'){const r={};for(const key of new Set([...Object.keys(a),...Object.keys(b)]))r[key]=mixv(a[key],b[key],k);return r}
 return k<.5?a:b}
/* 팔다리 표현 방식(각도/손발고정/방향)이 다른 두 자세 사이는 방향으로 바꿔서 보간 */
const LK=['lr','ll','ar','al'];
const KIND=(P,K)=>P[K]&&!Array.isArray(P[K])?'d':(P.ik&&P.ik[K])?'ik':'fk';
function dirs(P){if(P.__d)return P.__d;const q=(P.gl===false?rig(P):groundQ(Object.assign({},P,{_cl:1}),P.gr,P.lift)[1]).pts,d={};/* 바닥에 놓인 실제 모양에서 방향을 뽑음 */
 ['r','l'].forEach(s=>{d['l'+s]={t:nrm(sub(q['knee'+s],q['hip'+s])),s:nrm(sub(q['ank'+s],q['knee'+s])),f:nrm(sub(q['toe'+s],q['heel'+s]))};
  d['a'+s]={u:nrm(sub(q['elb'+s],q['sh'+s])),f:nrm(sub(q['wr'+s],q['elb'+s])),h:nrm(sub(q['hand'+s],q['wr'+s]))}});
 Object.defineProperty(P,'__d',{value:d,enumerable:false});return d}
function unify(A,B){let A2=A,B2=B;
 for(const K of LK){const ka=KIND(A,K),kb=KIND(B,K);if(ka===kb)continue;
  if(A2===A){A2=Object.assign({},A);if(A.ik)A2.ik=Object.assign({},A.ik)}if(B2===B){B2=Object.assign({},B);if(B.ik)B2.ik=Object.assign({},B.ik)}
  A2[K]=dirs(A)[K];B2[K]=dirs(B)[K];if(A2.ik)delete A2.ik[K];if(B2.ik)delete B2.ik[K]}
 return [A2,B2]}
const PDEF={p:[0,1,0],o:[0,0,0],s:[0,0,0],n:[0,0]};
/* 한쪽 키프레임에만 있는 몸 위치·기울기는 기본값과 섞어 부드럽게(순간이동 방지) */
function fillDef(A,B){let A2=A,B2=B;for(const k in PDEF){if(A[k]===undefined&&B[k]!==undefined){if(A2===A)A2=Object.assign({},A);A2[k]=PDEF[k]}if(B[k]===undefined&&A[k]!==undefined){if(B2===B)B2=Object.assign({},B);B2[k]=PDEF[k]}}return [A2,B2]}
function mixPose(A,B,t){[A,B]=unify(A,B);[A,B]=fillDef(A,B);const k=mj(t),kl=mj(cl((t-.06)/.94)),kh=mj(cl((t-.1)/.9)),o={};
 for(const key of new Set([...Object.keys(A),...Object.keys(B)]))o[key]=key==='ik'?mixIK(A.ik,B.ik,kl):mixv(A[key],B[key],key==='n'?kh:LIMB.has(key)?kl:k);return o}
/* 손발 목표: 형식이 다르거나 기준점이 있는 목표는 양쪽 위치를 계산해 섞음(중간에 순간이동 방지) */
function mixIK(a,b,k){if(!a)return b;if(!b)return a;const r={};for(const K of new Set([...Object.keys(a),...Object.keys(b)])){const x=a[K],y=b[K];if(x==null||y==null){r[K]=x==null?y:x;continue}
 if(Array.isArray(x)&&Array.isArray(y)&&typeof x[0]==='number'&&typeof y[0]==='number'&&x.length===y.length)r[K]=x.map((v,i)=>v+(y[i]-v)*k);else r[K]={mix:[x,y,k]}}return r}
const crv=(p0,p1,p2,p3,t)=>{if(typeof p1==='number'){const a=p0===undefined?p1:p0,d=p3===undefined?p2:p3;const t2=t*t,t3=t2*t;return .5*((2*p1)+(-a+p2)*t+(2*a-5*p1+4*p2-d)*t2+(-a+3*p1-3*p2+d)*t3)}
 if(Array.isArray(p1)){if(typeof p1[0]!=='number')return t<.5?p1:p2;return p1.map((v,i)=>crv(p0&&p0[i],v,p2&&p2[i]!==undefined?p2[i]:v,p3&&p3[i],t))}
 if(p1&&typeof p1==='object'){const r={};for(const key of new Set([...Object.keys(p1),...Object.keys(p2||{})]))r[key]=crv(p0&&p0[key],p1[key]===undefined?p2[key]:p1[key],p2&&p2[key]!==undefined?p2[key]:p1[key],p3&&p3[key],t);return r}
 return t<.5?p1:p2};
function timeline(E){const n=E.f.length,seq=[];let T=0;
 const loop=E.pp?[...Array(n).keys(),...[...Array(n).keys()].slice(1,-1).reverse()]:[...Array(n).keys()];
 loop.forEach((i,j)=>{const nx=loop[(j+1)%loop.length],hold=Array.isArray(E.w)?E.w[j%E.w.length]:(E.w===undefined?350:E.w),move=Array.isArray(E.d)?E.d[j%E.d.length]:(E.d||1000);
  if(hold)seq.push({a:i,b:i,s:T,e:T+hold,j});T+=hold;seq.push({a:i,b:nx,s:T,e:T+move,j});T+=move});return {seq,T,loop}}
function poseAt(E,ms){const tl=E._tl||(E._tl=timeline(E)),t=((ms%tl.T)+tl.T)%tl.T;
 const g=tl.seq.find(x=>t>=x.s&&t<x.e)||tl.seq[0];if(g.a===g.b)return Object.assign({},E.f[g.a],{_seg:[g.a,g.a,0]});
 const u=(t-g.s)/(g.e-g.s);let r;
 if(E.cy){const L=tl.loop,m=L.length,j=g.j,Q4=[E.f[L[(j-1+m)%m]],E.f[g.a],E.f[g.b],E.f[L[(j+2)%m]]];const ks=Object.keys(PDEF).filter(k=>Q4.some(q=>q[k]!==undefined));const F4=ks.length?Q4.map(q=>{const c=Object.assign({},q);ks.forEach(k=>{if(c[k]===undefined)c[k]=PDEF[k]});return c}):Q4;r=crv(F4[0],F4[1],F4[2],F4[3],u)}
 else r=mixPose(E.f[g.a],E.f[g.b],u);r._seg=[g.a,g.b,u];return r}

/* ── 강조 부위 (주황색으로 빛남) ── */
const HS={
 g:[['pel',[-.085,-.065,.075],.11],['pel',[-.085,-.065,-.075],.11]],gr:[['pel',[-.085,-.065,.075],.11]],gl:[['pel',[-.085,-.065,-.075],.11]],
 gmr:[['pel',[-.03,-.0,.14],.085]],gml:[['pel',[-.03,-.0,-.14],.085]],
 hfr:[['pel',[.075,-.1,.085],.075]],hfl:[['pel',[.075,-.1,-.085],.075]],
 qr:[['thr',[.045,-.13,0],.09],['thr',[.045,-.29,0],.08]],ql:[['thl',[.045,-.13,0],.09],['thl',[.045,-.29,0],.08]],
 hmr:[['thr',[-.045,-.17,0],.09],['thr',[-.045,-.32,0],.075]],hml:[['thl',[-.045,-.17,0],.09],['thl',[-.045,-.32,0],.075]],
 adr:[['thr',[0,-.14,-.05],.08],['thr',[0,-.27,-.045],.07]],adl:[['thl',[0,-.14,.05],.08],['thl',[0,-.27,.045],.07]],
 cr:[['shr',[-.04,-.13,0],.07]],cl:[['shl',[-.04,-.13,0],.07]],
 core:[['abd',[.08,0,0],.11]],obl:[['abd',[.02,.02,.12],.08],['abd',[.02,.02,-.12],.08]],
 scr:[['chest',[-.095,.18,.085],.085]],scl:[['chest',[-.095,.18,-.085],.085]],
 rcr:[['chest',[-.06,.215,.15],.07],['uar',[-.02,-.03,0],.055]],rcl:[['chest',[-.06,.215,-.15],.07],['ual',[-.02,-.03,0],.055]],
 dr:[['uar',[0,-.05,0],.07]],dl:[['ual',[0,-.05,0],.07]],
 sar:[['chest',[.03,.1,.14],.075]],sal:[['chest',[.03,.1,-.14],.075]],
 latr:[['chest',[-.07,.04,.12],.09]],latl:[['chest',[-.07,.04,-.12],.09]],
 pecr:[['chest',[.09,.15,.08],.08]],pecl:[['chest',[.09,.15,-.08],.08]],
 trap:[['chest',[-.07,.27,.07],.07],['chest',[-.07,.27,-.07],.07]]};
function spots(R,hl){const out=[];(hl||[]).forEach(h=>(HS[h]||[]).forEach(([f,off,r])=>{const fr=R.F[f];if(!fr)return;out.push([...add(fr[0],mv(fr[1],off)),r])}));return out.slice(0,12)}

/* ── WebGL 렌더러 ── */
const VS='attribute vec2 a;varying vec2 v;void main(){v=a*.5+.5;gl_Position=vec4(a,0.,1.);}';
const FS=`precision highp float;varying vec2 v;
uniform vec2 uRes;uniform vec3 uRo,uCx,uCy,uCz;uniform float uTan,uTime,uNb;
uniform vec4 uS[34];uniform vec4 uE[16];uniform vec4 uH[12];uniform vec4 uBx[6];uniform vec4 uP[5];uniform vec4 uMat;
float smin(float a,float b,float k){float h=max(k-abs(a-b),0.)/k;return min(a,b)-h*h*k*.25;}
float sdRC(vec3 p,vec3 a,vec3 b,float r1,float r2){vec3 ba=b-a;float l2=dot(ba,ba);float rr=r1-r2;float a2=l2-rr*rr;float il2=1./l2;vec3 pa=p-a;float y=dot(pa,ba);float z=y-l2;vec3 q=pa*l2-ba*y;float x2=dot(q,q);float y2=y*y*l2;float z2=z*z*l2;float k=sign(rr)*rr*rr*x2;
 if(sign(z)*a2*z2>k)return sqrt(x2+z2)*il2-r2;if(sign(y)*a2*y2<k)return sqrt(x2+y2)*il2-r1;return (sqrt(x2*a2*il2)+y*rr)*il2-r1;}
float sdEl(vec3 p,vec3 r){float k0=length(p/r);float k1=length(p/(r*r));return k0*(k0-1.)/k1;}
#define EL(i,p) sdEl(vec3(dot(p-uE[i*4].xyz,uE[i*4+1].xyz),dot(p-uE[i*4].xyz,uE[i*4+2].xyz),dot(p-uE[i*4].xyz,uE[i*4+3].xyz)),vec3(uE[i*4].w,uE[i*4+1].w,uE[i*4+2].w))
float sdBox(vec3 p,vec3 b){vec3 q=abs(p)-b;return length(max(q,0.))+min(max(q.x,max(q.y,q.z)),0.)-.012;}
vec2 mapB(vec3 p){float pe=EL(0,p),ab=EL(1,p),ch=EL(2,p),hd=EL(3,p);
 float d=smin(pe,ab,.07);d=smin(d,ch,.07);float best=pe,id=20.;if(ab<best){best=ab;id=21.;}if(ch<best){best=ch;id=22.;}
 for(int i=0;i<17;i++){vec4 a=uS[i*2],b=uS[i*2+1];float s=sdRC(p,a.xyz,b.xyz,a.w,b.w);d=smin(d,s,i==15?.008:.024);if(s<best){best=s;id=float(i);}}
 d=smin(d,hd,.035);if(hd<best){best=hd;id=23.;}return vec2(d,id);}
vec2 mapP(vec3 p){float d=1e5,id=30.;
 for(int i=0;i<3;i++){if(float(i)<uNb){float b=sdBox(p-uBx[i*2].xyz,uBx[i*2+1].xyz);if(b<d){d=b;id=30.+uBx[i*2].w;}}}
 if(uP[0].w>0.){float b=length(p-uP[0].xyz)-uP[0].w;if(b<d){d=b;id=34.;}}
 if(uP[1].w>0.){vec3 a=uP[1].xyz,c=uP[2].xyz;vec3 ax=normalize(c-a);float b=sdRC(p,a,c,.014,.014);
  float l1=length(p-a-ax*dot(p-a,ax))-.042;float l2=abs(dot(p-a,ax))-.025;float w1=max(l1,l2);
  float m1=length(p-c-ax*dot(p-c,ax))-.042;float m2=abs(dot(p-c,ax))-.025;float w2=max(m1,m2);b=min(b,min(w1,w2));if(b<d){d=b;id=35.;}}
 return vec2(d,id);}
vec2 map(vec3 p){vec2 a=mapB(p);vec2 b=mapP(p);return a.x<b.x?a:b;}
float sph(vec3 ro,vec3 rd,vec4 s){vec3 oc=ro-s.xyz;float b=dot(oc,rd);float c=dot(oc,oc)-s.w*s.w;float h=b*b-c;if(h<0.)return -1.;return -b-sqrt(h);}
vec3 nor(vec3 p){vec2 e=vec2(.0007,-.0007);return normalize(e.xyy*map(p+e.xyy).x+e.yyx*map(p+e.yyx).x+e.yxy*map(p+e.yxy).x+e.xxx*map(p+e.xxx).x);}
float sha(vec3 ro,vec3 rd,float mint,float tmax){float res=1.,t=mint;for(int i=0;i<22;i++){float h=map(ro+rd*t).x;res=min(res,9.*h/t);t+=clamp(h,.015,.18);if(res<.004||t>tmax)break;}return clamp(res,0.,1.);}
float aoc(vec3 p,vec3 n,float sc){float o=0.,s=1.;for(int i=0;i<5;i++){float h=.012+sc*float(i);o+=(h-map(p+n*h).x)*s;s*=.75;}return clamp(1.-2.2*o,0.,1.);}
vec3 bodyCol(float id,vec3 p){vec3 skin=vec3(.83,.63,.5),shirt=vec3(.15,.3,.47),shorts=vec3(.13,.13,.15),shoe=vec3(.86,.86,.88),hair=vec3(.1,.085,.075);
 if(id<.5||abs(id-3.)<.5){vec3 a=id<.5?uS[0].xyz:uS[6].xyz;vec3 b=id<.5?uS[1].xyz:uS[7].xyz;float t=dot(p-a,b-a)/dot(b-a,b-a);return mix(shorts,skin,smoothstep(.36,.39,t));}
 if(abs(id-2.)<.5||abs(id-5.)<.5)return shoe;
 if(abs(id-6.)<.5||abs(id-9.)<.5){vec3 a=id<7.?uS[12].xyz:uS[18].xyz;vec3 b=id<7.?uS[13].xyz:uS[19].xyz;float t=dot(p-a,b-a)/dot(b-a,b-a);return mix(shirt,skin,smoothstep(.3,.33,t));}
 if(abs(id-13.)<.5||abs(id-14.)<.5||abs(id-21.)<.5||abs(id-22.)<.5)return shirt;
 if(abs(id-20.)<.5)return shorts;
 if(abs(id-23.)<.5){vec3 q=p-uE[12].xyz;vec3 l=vec3(dot(q,uE[13].xyz),dot(q,uE[14].xyz),dot(q,uE[15].xyz));float hr=max(smoothstep(.01,.03,l.y+.02-l.x*.55),smoothstep(-.0,-.03,l.x));hr*=smoothstep(-.06,-.03,l.y+.02);float ey=1.-smoothstep(.007,.012,length(vec2(l.y-.012,abs(l.z)-.034)));ey*=step(.06,l.x);return mix(mix(skin,hair,hr),vec3(.05),ey);}
 if(id>29.5&&id<30.5)return vec3(.25,.26,.3);if(id>30.5&&id<31.5)return vec3(.2,.3,.48);if(id>31.5&&id<32.5)return vec3(.2,.2,.23);
 if(id>33.5&&id<34.5)return vec3(.8,.88,.3);if(id>34.5)return vec3(.55,.56,.6);
 return skin;}
void main(){vec2 fc=v*uRes;vec2 uv=(2.*fc-uRes)/uRes.y;vec3 rd=normalize(uCz+uv.x*uTan*uCx+uv.y*uTan*uCy);vec3 ro=uRo;
 vec3 bg=mix(vec3(.004,.004,.006),vec3(.02,.02,.026),v.y);bg*=1.-.25*length(v-.5);
 vec3 col=bg;vec3 L=normalize(vec3(-.4,.88,.5));
 float tb=1e9;float idb=-1.;float tb0=sph(ro,rd,uP[3]);
 if(tb0>-uP[3].w*3.){float t=max(tb0,.01);for(int i=0;i<110;i++){vec2 h=map(ro+rd*t);if(h.x<.0006*t){tb=t;idb=h.y;break;}t+=h.x*.92;if(t>tb0+uP[3].w*2.2+.2)break;}}
 float tf=rd.y<-1e-4?-ro.y/rd.y:1e9;
 if(tb<tf&&idb>=0.){vec3 p=ro+rd*tb;vec3 n=nor(p);vec3 c=pow(bodyCol(idb,p),vec3(2.2));
  float hot=0.;for(int i=0;i<12;i++){vec4 h=uH[i];if(h.w>0.)hot=max(hot,1.-smoothstep(h.w*.4,h.w,length(p-h.xyz)));}
  c=mix(c,vec3(1.,.47,.1),hot*.82);
  float dif=clamp(dot(n,L),0.,1.);float sh=dif>.001?sha(p+n*.004,L,.02,1.6):0.;float ao=aoc(p,n,.025);
  float sky=.55+.45*n.y;float bou=clamp(-n.y,0.,1.);float fre=pow(1.-clamp(dot(n,-rd),0.,1.),3.);
  vec3 lin=dif*sh*vec3(1.35,1.22,1.08)+sky*ao*vec3(.3,.33,.42)+bou*ao*vec3(.1,.08,.07)+fre*ao*vec3(.35,.36,.42)*.9+.03;
  float sp=pow(clamp(dot(reflect(rd,n),L),0.,1.),20.)*sh*(idb>29.5?.5:.18);
  col=c*lin+sp+vec3(1.,.42,.08)*hot*(.16+.1*sin(uTime*4.2));
 }else if(tf<1e8){vec3 p=ro+rd*tf;vec2 m=abs(p.xz-uMat.xy)-uMat.zw;float inm=1.-smoothstep(-.004,.004,max(m.x,m.y));
  vec3 c=mix(vec3(.022,.022,.027),vec3(.045,.048,.06),inm);
  float sh=1.;float ao=1.;float tsh=sph(p,L,uP[3]);if(tsh>-uP[3].w*3.){sh=sha(p+vec3(0,.002,0),L,.01,2.5);ao=aoc(p,vec3(0,1,0),.05);}
  c*=(.35+.65*sh)*(.4+.6*ao);
  float fd=length(p.xz-uMat.xy);c=mix(c,bg,smoothstep(1.6,4.,fd));col=c;}
 col=pow(col,vec3(.4545));gl_FragColor=vec4(col,1.);}`;
let gl=null,cv=null,prog=null,U={},glFail=false;
function initGL(){if(gl||glFail)return gl;cv=document.createElement('canvas');
 gl=cv.getContext('webgl',{antialias:false,preserveDrawingBuffer:true,alpha:false})||cv.getContext('experimental-webgl');
 if(!gl){glFail=true;return null}
 const sh=(t,s)=>{const o=gl.createShader(t);gl.shaderSource(o,s);gl.compileShader(o);if(!gl.getShaderParameter(o,gl.COMPILE_STATUS))throw new Error(gl.getShaderInfoLog(o));return o};
 try{prog=gl.createProgram();gl.attachShader(prog,sh(gl.VERTEX_SHADER,VS));gl.attachShader(prog,sh(gl.FRAGMENT_SHADER,FS));gl.linkProgram(prog);
  if(!gl.getProgramParameter(prog,gl.LINK_STATUS))throw new Error(gl.getProgramInfoLog(prog))}catch(e){console.error(e);glFail=true;gl=null;return null}
 gl.useProgram(prog);const b=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,b);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array([-1,-1,3,-1,-1,3]),gl.STATIC_DRAW);
 const a=gl.getAttribLocation(prog,'a');gl.enableVertexAttribArray(a);gl.vertexAttribPointer(a,2,gl.FLOAT,false,0,0);
 ['uRes','uRo','uCx','uCy','uCz','uTan','uTime','uNb','uS','uE','uH','uBx','uP','uMat'].forEach(n=>U[n]=gl.getUniformLocation(prog,n+(/^u(S|E|H|Bx|P)$/.test(n)?'[0]':'')));
 return gl}

/* 장면 데이터 → 유니폼 */
const fS=new Float32Array(34*4),fE=new Float32Array(16*4),fH=new Float32Array(12*4),fB=new Float32Array(6*4),fP=new Float32Array(5*4);
function upload(R,E,P,cam,w,h,time){
 fS.fill(0);R.segs.forEach((s,i)=>{fS.set([...s[0],s[2],...s[1],s[3]],i*8);if(len(sub(s[0],s[1]))<1e-4)fS[i*8+4]+=1e-4});
 R.ells.forEach((e,i)=>{const [c,M,r]=e;fE.set([...c,r[0],...M[0],r[1],...M[1],r[2],...M[2],0],i*16)});
 fH.fill(0);spots(R,P.hl||E.hl).forEach((s,i)=>fH.set(s,i*4));
 fB.fill(0);(E.box||[]).slice(0,3).forEach((b,i)=>fB.set([b[0],b[1]/2,b[2],b[6]||0,b[3]/2,b[1]/2,b[4]/2,0],i*8));
 fP.fill(0);
 if(P.ball){const hn=R.pts[E.ballL?'handl':'handr'];fP.set([...add(hn,P.ball),.034],0)}
 if(E.db){const s=E.db,wr=R.pts['wr'+s],F=R.F['fa'+s][1],ax=F[2],c=add(wr,mul(nrm(sub(R.pts['hand'+s],wr)),.04));fP.set([...add(c,mul(ax,-.075)),1],4);fP.set([...add(c,mul(ax,.075)),1],8)}
 const bs=bound(R,E);fP.set(bs,12);
 gl.uniform2f(U.uRes,w,h);gl.uniform3fv(U.uRo,cam.ro);gl.uniform3fv(U.uCx,cam.x);gl.uniform3fv(U.uCy,cam.y);gl.uniform3fv(U.uCz,cam.z);gl.uniform1f(U.uTan,cam.tan);
 gl.uniform1f(U.uTime,time/1000);gl.uniform1f(U.uNb,(E.box||[]).length);
 gl.uniform4fv(U.uS,fS);gl.uniform4fv(U.uE,fE);gl.uniform4fv(U.uH,fH);gl.uniform4fv(U.uBx,fB);gl.uniform4fv(U.uP,fP);
 const m=E._mat;gl.uniform4f(U.uMat,m[0],m[1],m[2],m[3])}
function bound(R,E){let lo=[1e9,1e9,1e9],hi=[-1e9,-1e9,-1e9];const ex=(p,r)=>{for(let i=0;i<3;i++){lo[i]=Math.min(lo[i],p[i]-r);hi[i]=Math.max(hi[i],p[i]+r)}};
 R.segs.slice(0,16).forEach(s=>{ex(s[0],s[2]);ex(s[1],s[3])});R.ells.forEach(e=>ex(e[0],.17));
 (E.box||[]).forEach(b=>{ex([b[0]-b[3]/2,0,b[2]-b[4]/2],0);ex([b[0]+b[3]/2,b[1],b[2]+b[4]/2],0)});
 if(E.db)ex(R.pts['wr'+E.db],.15);
 const c=mul(add(lo,hi),.5);return [...c,len(sub(hi,lo))/2+.08]}

/* 애니메이션 전체 범위로 카메라 자동 맞춤 */
function extent(E){if(E._ext)return E._ext;const tl=E._tl||(E._tl=timeline(E));let lo=[1e9,1e9,1e9],hi=[-1e9,-1e9,-1e9];
 const ex=(p,r)=>{for(let i=0;i<3;i++){lo[i]=Math.min(lo[i],p[i]-r);hi[i]=Math.max(hi[i],p[i]+r)}};
 const S=[];const addR=P=>{const R=solve(E,P);R.segs.slice(0,16).forEach(s=>{ex(s[0],s[2]);ex(s[1],s[3]);S.push([s[0],s[2]],[s[1],s[3]])});R.ells.forEach(e=>{const r=Math.max(...e[2])*.85;ex(e[0],r);S.push([e[0],r])});if(P.ball){const b=add(R.pts[E.ballL?'handl':'handr'],P.ball);ex(b,.04);S.push([b,.04])}};
 E.f.forEach(addR);for(let t=0;t<tl.T;t+=tl.T/24)addR(poseAt(E,t));
 (E.box||[]).forEach(b=>{for(let i=0;i<8;i++){const c=[b[0]+(i&1?.5:-.5)*b[3],i&2?b[1]:0,b[2]+(i&4?.5:-.5)*b[4]];ex(c,0);S.push([c,0])}});
 /* 발밑 그림자·바닥이 조금 보이게 */
 const cx=(lo[0]+hi[0])/2,cz=(lo[2]+hi[2])/2;E._mat=[cx,cz,Math.max(.5,(hi[0]-lo[0])/2+.25),Math.max(.42,(hi[2]-lo[2])/2+.2)];
 S.push([[lo[0]-.04,0,cz],0],[[hi[0]+.04,0,cz],0],[[cx,0,lo[2]-.04],0],[[cx,0,hi[2]+.04],0]);
 return E._ext=[lo,hi,S]}
function camera(E,az,el,asp){const [lo,hi,S]=extent(E),fov=26*D,tanV=Math.tan(fov/2),tanH=tanV*asp;
 const ca=Math.cos(az*D),sa=Math.sin(az*D),ce=Math.cos(el*D),se=Math.sin(el*D);
 const back=[sa*ce,se,ca*ce],z=mul(back,-1),x=nrm(cross(z,[0,1,0])),y=cross(x,z);
 let tg=mul(add(lo,hi),.5),d=3;const mx=1.06,my=1.08;
 for(let it=0;it<5;it++){let xmin=1e9,xmax=-1e9,ymin=1e9,ymax=-1e9;
  S.forEach(([c,r])=>{const q=sub(c,tg),pz=dot(q,z)+d,k=1/Math.max(.2,pz),px=dot(q,x),py=dot(q,y);xmin=Math.min(xmin,(px-r)*k);xmax=Math.max(xmax,(px+r)*k);ymin=Math.min(ymin,(py-r)*k);ymax=Math.max(ymax,(py+r)*k)});
  /* 화면 비율로 필요한 거리 비례 조정 후 중심 이동 */
  const need=Math.max((xmax-xmin)/2*mx/tanH,(ymax-ymin)/2*my/tanV);
  tg=add(tg,add(mul(x,(xmin+xmax)/2*d),mul(y,(ymin+ymax)/2*d)));d=Math.max(1,d*need)}
 return {ro:add(tg,mul(back,d)),x,y,z,tan:tanV}}

function render(E,P,az,el,w,h,time){if(!initGL())return false;
 if(cv.width!==w||cv.height!==h){cv.width=w;cv.height=h}gl.viewport(0,0,w,h);
 const R=solve(E,P),cam=camera(E,az,el,w/h);upload(R,E,P,cam,w,h,time);gl.drawArrays(gl.TRIANGLES,0,3);return true}

/* ── 화면 연결 ── */
const FXE={};
const getA=E=>E&&(typeof E.anim==='string'?FXE[E.anim]:E);
const view=A=>A.cam||[30,10];
const pk=A=>A.f[A.peak===undefined?Math.min(1,A.f.length-1):A.peak];
let raf=0,t0=0,last=0,qScale=1;
function liveHTML(id,cls,st,mx){return `<canvas data-fx="${id}"${mx?' data-mx="1"':''} class="fx3 ${cls||''}" style="${mx?'transform:scaleX(-1);':''}${st||''}"></canvas>`}
function thumbHTML(id,cls,st,mx){return `<canvas data-fxs="${id}"${mx?' data-mx="1"':''} class="fx3 ${cls||''}" style="${mx?'transform:scaleX(-1);':''}${st||''}"></canvas>`}
function sizeOf(el,sc){const r=el.getBoundingClientRect(),dp=Math.min(window.devicePixelRatio||1,2)*sc;return [Math.max(2,Math.round(r.width*dp)),Math.max(2,Math.round(r.height*dp)),r]}
function blit(el,w,h){if(el.width!==w||el.height!==h){el.width=w;el.height=h}const c=el.getContext('2d');c.drawImage(cv,0,0,w,h)}
function noGL(el,w,h){el.width=w;el.height=h;const c=el.getContext("2d");c.fillStyle="#0e0e11";c.fillRect(0,0,w,h);c.fillStyle="#999";c.font=Math.round(h/9)+"px sans-serif";c.textAlign="center";c.fillText("3D 그림 표시 불가",w/2,h/2);c.font=Math.round(h/13)+"px sans-serif";c.fillText("(설명을 보고 따라 해 주세요)",w/2,h/2+h/8)}
function tick(now){const lives=[...document.querySelectorAll('canvas[data-fx]')],ths=[...document.querySelectorAll('canvas[data-fxs]:not([data-done])')];
 if(!lives.length&&!ths.length){raf=0;return}
 if(!t0)t0=now;
 if(ths.length){const st=performance.now();for(const el of ths){const A=getA(FXE[el.dataset.fxs]);const [w,h,r]=sizeOf(el,1);if(!r.width){continue}
  const v=view(A);if(render(A,pk(A),v[0],v[1],w,h,0))blit(el,w,h);else noGL(el,w,h);el.dataset.done=1;if(performance.now()-st>24)break}}
 if(now-last>=33){last=now;lives.forEach(el=>{const A=getA(FXE[el.dataset.fx]);if(!A)return;const [w,h,r]=sizeOf(el,qScale);if(!r.width||r.bottom<0||r.top>innerHeight)return;
  const v=view(A),az=v[0]+(+el.dataset.daz||0),elv=Math.max(-5,Math.min(70,v[1]+(+el.dataset.del||0)));
  const s=performance.now();if(render(A,poseAt(A,now-t0),az,elv,w,h,now))blit(el,w,h);else{noGL(el,w,h);el.removeAttribute("data-fx")}const ms=performance.now()-s;
  if(ms>30&&qScale>.5)qScale-=.05;else if(ms<12&&qScale<1)qScale+=.02;
  if(!el._drag)bindDrag(el)})}
 raf=requestAnimationFrame(tick)}
function bindDrag(el){el._drag=1;let sx=0,sy=0,b0=0,c0=0,on=false;el.style.touchAction='pan-y';
 el.addEventListener('pointerdown',e=>{on=true;sx=e.clientX;sy=e.clientY;b0=+el.dataset.daz||0;c0=+el.dataset.del||0;try{el.setPointerCapture(e.pointerId)}catch(_){}});
 el.addEventListener('pointermove',e=>{if(!on)return;const dx=(e.clientX-sx)*(el.dataset.mx?-1:1),dy=e.clientY-sy;el.dataset.daz=b0-dx*.5;el.dataset.del=c0+dy*.3});
 const up=()=>{on=false};el.addEventListener('pointerup',up);el.addEventListener('pointercancel',up);
 el.addEventListener('dblclick',()=>{el.dataset.daz=0;el.dataset.del=0})}
function fxRun(){if(!raf)raf=requestAnimationFrame(tick)}
const O=(b,x)=>{const r=JSON.parse(JSON.stringify(b));for(const k in x){const v=JSON.parse(JSON.stringify(x[k]));if(k==='ik'&&r.ik&&v)Object.assign(r.ik,v);else r[k]=v}return r};
window.FX={FXE,fxLive:liveHTML,fxStatic:thumbHTML,fxRun,rig,solve,poseAt,O,getA,render,ok:()=>!!initGL(),BD,canvas:()=>cv};
})();

/* ════ 기능성 운동 화면 (프로그램 목록 → 상세 → 따라하기) ════ */
(function(){
const css=`.fxc{background:#ffffff06;border:1px solid #ffffff0f;border-radius:16px;padding:12px;margin-bottom:10px}
.fxp{display:flex;gap:12px;align-items:center;cursor:pointer}.fxp canvas{width:92px;height:76px;flex:none;border-radius:12px;background:#0e0e11}
.fxp b{display:block;font-size:15px;line-height:1.3}.fxsrc{font-size:11.5px;color:var(--sub);margin:4px 0 12px}.fxsrc a{color:var(--acc)}
.fxe{display:flex;gap:12px;align-items:flex-start}.fxe canvas{width:128px;height:105px;flex:none;border-radius:12px;background:#0e0e11}
.fxe .n{font-weight:700;font-size:15px}.fxdose{display:inline-block;margin:4px 0 6px;padding:2px 9px;border-radius:99px;background:#d6b47c22;color:var(--acc);font-size:12px;font-weight:700}
.fxe ol,.fxbig ol{margin:0 0 0 18px;font-size:13px;line-height:1.55;color:var(--txt)}.fxe ol li,.fxbig ol li{margin-bottom:2px}
.fxcue{font-size:12.5px;color:#9fd8b8;margin-top:6px;line-height:1.5}.fxwarn{font-size:12.5px;color:#f0a090;margin-top:4px;line-height:1.5}
.fxbig canvas{width:100%;height:auto;touch-action:pan-y;cursor:grab;aspect-ratio:1.22;border-radius:18px;background:#0e0e11;display:block}
.fx3hint{position:absolute;right:10px;top:8px;font-size:11px;color:#fff9;background:#0008;padding:3px 8px;border-radius:10px;pointer-events:none}.fxbig{position:relative}
#fxplay{position:fixed;inset:0;z-index:40;background:#09090b;display:none;flex-direction:column;padding:calc(10px + env(safe-area-inset-top)) 16px calc(14px + env(safe-area-inset-bottom));overflow:auto}
#fxplay.on{display:flex}#fxplay .top{display:flex;align-items:center;gap:10px;margin-bottom:8px}#fxplay .top .t{flex:1;min-width:0;font-size:13px;color:var(--sub);white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
#fxplay .bar{height:4px;border-radius:9px;background:#ffffff12;overflow:hidden;margin-bottom:12px}#fxplay .bar i{display:block;height:100%;background:var(--gold)}
#fxplay .stage{position:relative}#fxplay .stage canvas{width:100%;height:auto;touch-action:pan-y;cursor:grab;max-height:42vh;aspect-ratio:1.22;border-radius:20px;background:#0e0e11;display:block}
#fxplay .side{position:absolute;left:12px;top:10px;font-size:12px;font-weight:700;padding:3px 10px;border-radius:99px;background:#000a;color:var(--acc)}
#fxplay h2{font-size:21px;margin:14px 0 2px}#fxplay .big{font-size:52px;font-weight:800;text-align:center;font-variant-numeric:tabular-nums;letter-spacing:-.02em;margin:6px 0 2px}
#fxplay .lbl{text-align:center;color:var(--sub);font-size:13px}#fxplay .ctl{display:flex;gap:10px;margin:12px 0}#fxplay .ctl button{flex:1}
#fxplay .rest{color:#7fa8d8}#fxplay .det{background:#ffffff06;border-radius:14px;padding:12px;margin-top:4px}`;
const st=document.createElement('style');st.textContent=css;document.head.appendChild(st);
const pl=document.createElement('div');pl.id='fxplay';document.body.appendChild(pl);
const E=k=>FX.FXE[k],P=id=>FXPROG.find(p=>p.id===id);
const doseTxt=(it,E)=>{const [k,sec,reps,sets,memo]=it;let s=sec?`${sec}초`:`${reps}회`;if(E&&E.sd)s+=' · 좌우 각각';if(sets>1)s+=` × ${sets}세트`;if(memo)s+=` · ${memo}`;return s};
const estMin=p=>{let t=0;p.it.forEach(it=>{const e=E(it[0]),n=(it[3]||1)*(e&&e.sd?2:1);t+=n*((it[1]||it[2]*3.5)+p.rest)});return Math.max(1,Math.round(t/60))};
const credit=p=>`<div class="fxsrc">📺 출처: <a href="${p.url}" target="_blank" rel="noopener">데스런 윤현용의 기능성운동 · 원본 영상 보기</a><br>영상의 동작 구성을 따라 정리했어요. 자세가 헷갈리면 영상과 함께 보세요.</div>`;
let grp='hip';
window.openFx=function(g){if(g)grp=g;const list=FXPROG.filter(p=>p.grp===grp);
 openModal(`<div class="row between"><h3>🧘 기능성 운동</h3><button class="x" onclick="closeModal()">✕</button></div>
 <div class="chips"><button class="chip ${grp==='hip'?'on':''}" onclick="openFx('hip')">고관절 · 골반</button><button class="chip ${grp==='sh'?'on':''}" onclick="openFx('sh')">어깨 통증 완화 챌린지</button></div>
 <div class="sub" style="font-size:12px;margin:0 2px 12px;line-height:1.5">${grp==='hip'?'고관절·골반 기능 향상 운동 재생목록의 운동 영상 9개를 루틴으로 만들었어요.':'Step 1(등척성)부터 Step 9(반사 훈련)까지 순서대로 — 쉬운 단계가 편해지면 다음 단계로 넘어가요. 통증이 10점 중 3점을 넘으면 강도를 낮춰요.'}</div>
 ${list.map(p=>`<div class="fxc fxp" onclick="fxProg('${p.id}')">${FX.fxStatic(p.it[0][0])}<div style="min-width:0;flex:1"><b>${esc(p.name)}</b><div class="sub" style="font-size:12px;margin-top:3px;line-height:1.45">${esc(p.desc)}</div><div class="sub" style="font-size:11.5px;margin-top:5px;color:var(--acc)">${p.it.length}동작 · 약 ${estMin(p)}분${lastFx(p.id)}</div></div></div>`).join('')}
 <div class="sub" style="font-size:11px;line-height:1.5;margin-top:4px">※ 유튜브 「데스런 윤현용의 기능성운동」 채널 영상의 동작 구성·순서·횟수를 따랐고, 설명은 앱에서 따라 하기 쉽게 새로 정리했어요. 통증이 심해지면 중단하고 전문가와 상담하세요.</div>`);FX.fxRun()};
function lastFx(id){for(let i=S.logs.length-1;i>=0;i--)if(S.logs[i].fx===id){const d=S.logs[i].date;return ` · 마지막 ${d===today()?'오늘':d.slice(5).replace('-','/')}`}return ''}
const exCard=(it,i)=>{const e=E(it[0]);return `<div class="fxc fxe" onclick="fxEx('${it[0]}')">${FX.fxStatic(it[0])}<div style="min-width:0;flex:1"><div class="n">${i+1}. ${esc(e.n)}</div><span class="fxdose">${doseTxt(it,e)}</span><div class="sub" style="font-size:12.5px;line-height:1.45">${esc(e.how[0])}</div><div class="sub" style="font-size:11.5px;margin-top:4px;color:var(--acc)">ⓘ 자세 자세히</div></div></div>`};
window.fxProg=function(id){const p=P(id);
 openModal(`<div class="row between"><button class="x" onclick="openFx()">‹ 목록</button><button class="x" onclick="closeModal()">✕</button></div>
 <h3 style="margin:4px 0 2px">${esc(p.name)}</h3><div class="sub" style="font-size:12.5px">${esc(p.desc)} · 약 ${estMin(p)}분</div>${credit(p)}
 <button class="btn" style="margin-bottom:14px" onclick="fxStart('${id}')">▶ 따라하기 시작</button>
 ${p.it.map(exCard).join('')}`);FX.fxRun()};
window.fxEx=function(k,back){const e=E(k),p=FXPROG.find(p=>p.it.some(it=>it[0]===k));
 openModal(`<div class="row between"><button class="x" onclick="${p?`fxProg('${p.id}')`:'closeModal()'}">‹ 뒤로</button><button class="x" onclick="closeModal()">✕</button></div>
 <h3 style="margin:4px 0 10px">${esc(e.n)}</h3><div class="fxbig">${FX.fxLive(k)}<span class="fx3hint">↔ 드래그해서 돌려보기</span>
 ${e.sd?'<div class="sub" style="font-size:12px;margin:8px 2px 0">↔ 그림은 한쪽 기준이에요. 반대쪽도 똑같이 해요.</div>':''}
 <div style="margin-top:12px"><b style="font-size:13px;color:var(--acc)">이렇게 해요</b><ol style="margin-top:6px">${e.how.map(s=>`<li>${esc(s)}</li>`).join('')}</ol></div>
 ${e.cue&&e.cue.length?`<div class="fxcue">✓ ${e.cue.map(esc).join('<br>✓ ')}</div>`:''}${e.warn?`<div class="fxwarn">⚠ ${esc(e.warn)}</div>`:''}
 <div class="sub" style="font-size:11.5px;margin-top:10px">🟠 주황색 = 힘이 들어가거나 늘어나는 곳</div></div>
 ${p?credit(p):''}`);FX.fxRun()};

/* 따라하기 */
let R=null,tm=0,wake=null;
function tone(f,d){try{audioCtx=audioCtx||new (window.AudioContext||window.webkitAudioContext)();const o=audioCtx.createOscillator(),g=audioCtx.createGain();o.frequency.value=f;o.connect(g);g.connect(audioCtx.destination);g.gain.setValueAtTime(.15,audioCtx.currentTime);o.start();o.stop(audioCtx.currentTime+(d||.12))}catch(e){}}
window.fxStart=function(id){const p=P(id),q=[];
 p.it.forEach((it,ii)=>{const e=E(it[0]),sets=it[3]||1,sides=e.sd?2:1;for(let s=0;s<sets;s++)for(let d=0;d<sides;d++)q.push({k:it[0],ii,sec:it[1]||0,reps:it[2]||0,set:s+1,sets,side:d,sides})});
 R={p,q,i:0,phase:'prep',left:5,paused:false,start:Date.now(),done:{}};closeModal();pl.classList.add('on');document.body.style.overflow='hidden';
 try{navigator.wakeLock&&navigator.wakeLock.request('screen').then(w=>wake=w).catch(()=>{})}catch(e){}
 clearInterval(tm);tm=setInterval(fxTick,250);R.last=Date.now();fxDraw()};
function cur(){return R.q[R.i]}
function fxTick(){if(!R||R.paused){if(R)R.last=Date.now();return}const now=Date.now(),dt=(now-R.last)/1000;R.last=now;
 const c=cur();if(R.phase==='work'&&!c.sec)return;
 const before=Math.ceil(R.left);R.left-=dt;const after=Math.ceil(R.left);
 if(after!==before&&after<=3&&after>0)tone(R.phase==='work'?660:520);
 if(R.left<=0){tone(880,.25);next();return}
 const el=document.getElementById('fxt');if(el)el.textContent=fmt(R.left);const br=document.getElementById('fxbar2');if(br&&R.dur)br.style.width=(100*(1-R.left/R.dur))+'%'}
const fmt=s=>{s=Math.max(0,Math.ceil(s));return s>=60?Math.floor(s/60)+':'+String(s%60).padStart(2,'0'):String(s)};
function next(){const c=cur();
 if(R.phase==='prep'||R.phase==='rest'){R.phase='work';R.left=R.dur=c.sec||0;if(navigator.vibrate)navigator.vibrate(120);fxDraw();return}
 R.done[R.i]=1;
 if(R.i>=R.q.length-1){fxFinish(true);return}
 R.i++;const n=cur(),sameEx=n.k===c.k;R.phase='rest';R.left=R.dur=sameEx&&n.side!==c.side?5:R.p.rest;fxDraw()}
window.fxNext=()=>{if(!R)return;if(R.phase!=='work'){R.phase='rest';R.left=0;next();return}next()};
window.fxPrev=()=>{if(!R)return;if(R.i>0)R.i--;R.phase='work';const c=cur();R.left=R.dur=c.sec||0;fxDraw()};
window.fxPause=()=>{if(!R)return;R.paused=!R.paused;fxDraw()};
window.fxQuit=async()=>{if(!R)return;const n=Object.keys(R.done).length;
 if(n&&await ask('따라하기 종료\n지금까지 한 동작만 기록할까요?',{ok:'기록하고 종료',no:'기록 안 함'}))fxFinish(false);else{if(n||await ask('따라하기 종료\n그만할까요?',{ok:'종료',no:'계속'}))fxClose()}};
function fxClose(){clearInterval(tm);R=null;pl.classList.remove('on');pl.innerHTML='';document.body.style.overflow='';try{wake&&wake.release()}catch(e){}wake=null}
function fxFinish(all){const p=R.p,ex=[];
 p.it.forEach((it,ii)=>{const e=E(it[0]),sets=[];R.q.forEach((q,qi)=>{if(q.ii===ii&&R.done[qi]&&q.side===0)sets.push(q.sec?{w:0,r:0,t:q.sec}:{w:0,r:q.reps})});if(sets.length)ex.push({name:e.n,sets})});
 const min=Math.max(1,Math.round((Date.now()-R.start)/60000));
 if(ex.length){S.logs.push({id:uid(),date:today(),name:'🧘 '+p.name,min,ex,fx:p.id});save()}
 fxClose();if(typeof render==='function')render();
 openModal(`<div style="text-align:center"><div style="font-size:48px">🧘</div><h3>${all?'완료!':'기록했어요'}</h3><div class="sub">${esc(p.name)}</div>
 <div class="grid2" style="margin-top:16px"><div class="card" style="background:var(--card2)"><div class="sub">운동 시간</div><div class="big">${min}분</div></div><div class="card" style="background:var(--card2)"><div class="sub">동작</div><div class="big">${ex.length}개</div></div></div>
 <div class="sub" style="font-size:12px;line-height:1.5">${p.grp==='sh'?'어깨가 편해지면 다음 Step으로 넘어가 보세요.':'꾸준히 할수록 가동범위가 좋아져요.'}</div><button class="btn" onclick="closeModal()">확인</button></div>`)}
function fxDraw(){if(!R)return;const c=cur(),e=E(c.k),p=R.p,n=R.q.length,isW=R.phase==='work';
 const showK=isW?c.k:c.k,mx=c.side===1;
 const sideTxt=c.sides>1?(c.side?'반대쪽 (그림 좌우 반전)':'한쪽 먼저'):'';
 const setTxt=c.sets>1?`${c.set}/${c.sets}세트`:'';
 const head=R.phase==='prep'?'준비하세요':R.phase==='rest'?(R.i>0&&R.q[R.i-1].k===c.k?(c.side!==R.q[R.i-1].side?'반대쪽 준비':'휴식'):'휴식 · 다음 동작'):'';
 pl.innerHTML=`<div class="top"><button class="x" style="font-size:18px" onclick="fxQuit()">✕</button><div class="t">${esc(p.name)}</div><div class="sub" style="font-size:13px">${c.ii+1}/${p.it.length}</div></div>
 <div class="bar"><i style="width:${100*R.i/n}%"></i></div>
 <div class="stage">${FX.fxLive(showK,'','',mx)}<span class="fx3hint">↔ 드래그해서 돌려보기</span>${sideTxt?`<div class="side">${sideTxt}</div>`:''}</div>
 <h2>${esc(e.n)}</h2><div class="sub" style="font-size:13px">${[setTxt,doseTxt(p.it[c.ii],e)].filter(Boolean).join(' · ')}</div>
 ${isW?(c.sec?`<div class="big" id="fxt">${fmt(R.left)}</div><div class="lbl">초 남음 ${R.paused?'· 일시정지':''}</div>`:`<div class="big">${c.reps}<span style="font-size:22px">회</span></div><div class="lbl">다 하면 ‘완료’를 눌러요</div>`)
  :`<div class="big rest" id="fxt">${fmt(R.left)}</div><div class="lbl rest">${head}${R.paused?' · 일시정지':''}</div>`}
 <div class="bar" style="margin:10px 0 0;height:3px"><i id="fxbar2" style="width:0%;background:${isW?'var(--gold)':'#7fa8d8'}"></i></div>
 <div class="ctl"><button class="btn ghost" onclick="fxPrev()">⏮</button><button class="btn ghost" onclick="fxPause()">${R.paused?'▶':'⏸'}</button>${isW&&!c.sec?`<button class="btn" style="flex:2" onclick="fxNext()">✓ 완료</button>`:`<button class="btn ${isW?'ghost':''}" style="flex:2" onclick="fxNext()">${isW?'⏭ 다음':'▶ 바로 시작'}</button>`}</div>
 <div class="det fxbig"><ol>${e.how.map(s=>`<li>${esc(s)}</li>`).join('')}</ol>${e.cue&&e.cue.length?`<div class="fxcue">✓ ${e.cue.map(esc).join('<br>✓ ')}</div>`:''}${e.warn?`<div class="fxwarn">⚠ ${esc(e.warn)}</div>`:''}</div>
 <div class="fxsrc" style="margin-top:10px">📺 <a href="${p.url}" target="_blank" rel="noopener">원본 영상 · 데스런 윤현용의 기능성운동</a></div>`;
 FX.fxRun()}
})();
