/* 프로틴마왕 · 기능성 운동 — 움직이는 자세 그림 엔진
   자세 = 골반 위치(x,y) + 각 마디의 절대 각도(도: 0=오른쪽, 90=아래, -90=위, 180=왼쪽). 옆모습은 오른쪽을 봄.
   a/l = 가까운 쪽 팔·다리(밝게), A/L = 먼 쪽(어둡게). fw:1 = 정면 모습(골반·어깨 폭).
   k:{l:[x,y,굽힘,발각도], a:[x,y,굽힘]} = 손발 위치를 정하면 무릎·팔꿈치를 자동으로 계산(IK).
   s:{t,n,au,af,Au,Af,lt,ls,lf,Lt,Ls,Lf} = 마디 길이 배율(원근감). so:[dx,dy] = 어깨(날개뼈) 이동. */
(function(){
const R=Math.PI/180,FY=184;
const L={t:54,n:8,hr:10.5,ua:29,fa:26,th:42,sh:40,ft:13};
const pt=(o,a,l)=>[o[0]+l*Math.cos(a*R),o[1]+l*Math.sin(a*R)];
const lerpA=(a,b,k)=>{const d=((b-a)%360+540)%360-180;return a+d*k};
const NUM=new Set(['x','y','fw','lift']),ARR=new Set(['ball','so']);
function lerpPose(A,B,k){const o={};
 for(const key of new Set([...Object.keys(A),...Object.keys(B)])){const a=A[key],b=B[key];
  if(a===undefined){o[key]=b;continue}if(b===undefined){o[key]=a;continue}
  if(NUM.has(key))o[key]=a+(b-a)*k;
  else if(ARR.has(key))o[key]=a.map((v,i)=>v+(b[i]-v)*k);
  else if(key==='s'){const m={};for(const n of new Set([...Object.keys(a),...Object.keys(b)])){const va=a[n]===undefined?1:a[n],vb=b[n]===undefined?1:b[n];m[n]=va+(vb-va)*k}o[key]=m}
  else if(key==='k'){const m={};for(const n of new Set([...Object.keys(a),...Object.keys(b)])){const p=a[n],q=b[n];m[n]=!p?q:!q?p:p.map((v,i)=>{const w=q[i]===undefined?v:q[i];return v===undefined?w:i===3?lerpA(v,w,k):v+(w-v)*k})}o[key]=m}
  else if(key==='hl')o[key]=k<.5?a:b;
  else if(Array.isArray(a))o[key]=a.map((v,i)=>lerpA(v,b[i]===undefined?v:b[i],k));
  else if(typeof a==='number')o[key]=lerpA(a,b,k);else o[key]=k<.5?a:b}
 return o}
/* 두 마디 IK: o에서 목표 T=[x,y,굽힘방향]까지 */
function ik2(o,T,a,b){const dx=T[0]-o[0],dy=T[1]-o[1],d=Math.max(1,Math.min(Math.hypot(dx,dy),a+b-.01)),s=T[2]===undefined?1:T[2];
 const ph=Math.atan2(dy,dx)/R,al=Math.acos(Math.max(-1,Math.min(1,(a*a+d*d-b*b)/(2*a*d))))/R,a1=ph-s*al,j=pt(o,a1,a);return [a1,Math.atan2(T[1]-j[1],T[0]-j[0])/R]}
function joints(P){const s=P.s||{},k=n=>s[n]===undefined?1:s[n],w=P.fw||0,K=P.k||{},so=P.so||[0,0];
 const hip=[P.x,P.y],sh=pt(hip,P.t,L.t*k('t')),neck=pt(sh,P.h,L.n*k('n')),head=pt(neck,P.h,L.hr);
 const pr=P.t+90,hN=pt(hip,pr,-9*w),hF=pt(hip,pr,9*w);let sN=pt(sh,pr,-15*w),sF=pt(sh,pr,15*w);
 sN=[sN[0]+so[0],sN[1]+so[1]];sF=[sF[0]+(w?-so[0]:so[0]),sF[1]+so[1]];
 const arm=(o,a,p)=>{if(K[p])a=ik2(o,K[p],L.ua*k(p+'u'),L.fa*k(p+'f'));const e=pt(o,a[0],L.ua*k(p+'u')),h=pt(e,a[1],L.fa*k(p+'f'));return [o,e,h]};
 const leg=(o,l,p)=>{if(K[p])l=[...ik2(o,K[p],L.th*k(p+'t'),L.sh*k(p+'s')),K[p][3]===undefined?0:K[p][3]];const kn=pt(o,l[0],L.th*k(p+'t')),an=pt(kn,l[1],L.sh*k(p+'s')),to=pt(an,l[2]===undefined?0:l[2],L.ft*k(p+'f'));return [o,kn,an,to]};
 return {hip,sh,neck,head,an:arm(sN,P.a,'a'),af:arm(sF,P.A,'A'),ln:leg(hN,P.l,'l'),lf:leg(hF,P.L,'L')}}
function allPts(J){return [[J.hip,12],[J.sh,12],[J.head,11],...J.an.slice(1).map((p,i)=>[p,i?4.5:5]),...J.af.slice(1).map((p,i)=>[p,i?4.5:5]),...J.ln.slice(1).map((p,i)=>[p,[6.5,4.5,3][i]]),...J.lf.slice(1).map((p,i)=>[p,[6.5,4.5,3][i]])]}
function shift(J,dx,dy){const m=p=>[p[0]+dx,p[1]+dy];for(const key in J)J[key]=Array.isArray(J[key][0])?J[key].map(m):m(J[key]);return J}
const f1=v=>v.toFixed(1);
function cap(a,b,r1,r2,c){const dx=b[0]-a[0],dy=b[1]-a[1],d=Math.hypot(dx,dy),nx=-dy/(d||1),ny=dx/(d||1);
 if(d<Math.abs(r1-r2)+.6)return `<circle cx="${f1(a[0])}" cy="${f1(a[1])}" r="${Math.max(r1,r2)}" fill="${c}"/>`;
 return `<path d="M${f1(a[0]+nx*r1)} ${f1(a[1]+ny*r1)}L${f1(b[0]+nx*r2)} ${f1(b[1]+ny*r2)}A${r2} ${r2} 0 0 1 ${f1(b[0]-nx*r2)} ${f1(b[1]-ny*r2)}L${f1(a[0]-nx*r1)} ${f1(a[1]-ny*r1)}A${r1} ${r1} 0 0 1 ${f1(a[0]+nx*r1)} ${f1(a[1]+ny*r1)}Z" fill="${c}"/>`}
const C={n:'#ece5d8',nS:'#d9d0c0',f:'#77716a',fS:'#66615a',hl:'#f0b35c',hlF:'#a77a3e',hair:'#2c2824',ol:'#141317',mat:'#2a2a31'};
function drawJ(J,P,hl){hl=P.hl||hl||[];const H=n=>hl.includes(n),w=Math.abs(P.fw||0),out=[];
 const col=(seg,near)=>H(seg)?(near?C.hl:C.hlF):(near?C.n:C.f);
 const limbA=(A,near,p)=>cap(A[0],A[1],5.6,4.6,col(p+'u',near))+cap(A[1],A[2],4.6,3.6,col(p+'f',near))+`<circle cx="${f1(A[2][0])}" cy="${f1(A[2][1])}" r="4.3" fill="${col(p+'f',near)}"/>`;
 const limbL=(G,near,p)=>cap(G[0],G[1],8.6,6,col(p+'t',near))+cap(G[1],G[2],6,4.2,col(p+'s',near))+cap(G[2],G[3],4.4,2.8,near?C.nS:C.fS);
 const ol=s=>`<g stroke="${C.ol}" stroke-width="2.2" stroke-linejoin="round">${s}</g>`;
 const fn=w>.5;
 out.push(ol(limbL(J.lf,fn,'L')+limbA(J.af,fn,'A')));
 const tr=[11.5+2*w,12.5+3*w];
 out.push(ol(cap(J.hip,J.sh,tr[0],tr[1],H('t')?C.hl:C.n)+cap(J.sh,J.neck,4.6,4.6,C.n)+`<circle cx="${f1(J.head[0])}" cy="${f1(J.head[1])}" r="10.5" fill="${C.n}"/>`));
 if(H('sc'))[J.an[0],J.af[0]].forEach((p,i)=>out.push(`<circle cx="${f1(p[0])}" cy="${f1(p[1])}" r="7" fill="${C.hl}" opacity="${i&&!fn?.45:.85}"/>`));
 if(H('g')){if(w)[J.ln[0],J.lf[0]].forEach(g=>out.push(`<circle cx="${f1(g[0])}" cy="${f1(g[1])}" r="6.5" fill="${C.hl}" opacity=".8"/>`));else{const g=pt(J.hip,P.t-90,7);out.push(`<circle cx="${f1(g[0])}" cy="${f1(g[1])}" r="8.5" fill="${C.hl}" opacity=".85"/>`)}}
 if(H('hf')){const g=pt(J.hip,P.t+90,6);out.push(`<circle cx="${f1(g[0])}" cy="${f1(g[1])}" r="7.5" fill="${C.hl}" opacity=".85"/>`)}
 const hx=J.head[0],hy=J.head[1],r=10.6;
 if(!w){const c=lerpA(P.h,P.t-90,.5),a1=(c-70)*R,a2=(c+70)*R;
  out.push(`<path d="M${f1(hx+r*Math.cos(a1))} ${f1(hy+r*Math.sin(a1))}A${r} ${r} 0 0 1 ${f1(hx+r*Math.cos(a2))} ${f1(hy+r*Math.sin(a2))}Z" fill="${C.hair}"/>`)}
 else{const ax=Math.cos(P.h*R),ay=Math.sin(P.h*R),px=-ay,py=ax;
  out.push(`<path d="M${f1(hx+px*r)} ${f1(hy+py*r)}A${r} ${r} 0 0 0 ${f1(hx-px*r)} ${f1(hy-py*r)}Q${f1(hx+ax*2)} ${f1(hy+ay*2)} ${f1(hx+px*r)} ${f1(hy+py*r)}Z" fill="${C.hair}"/>`)}
 out.push(ol(limbL(J.ln,true,'l')+limbA(J.an,true,'a')));
 return out.join('')}
function props(E,P,J){const s=[];
 if(P.ball){const h=(E.ballA?J.af:J.an)[2];s.push(`<circle cx="${f1(h[0]+P.ball[0])}" cy="${f1(h[1]+P.ball[1])}" r="5.5" fill="#c8e05a" stroke="${C.ol}" stroke-width="1.5"/>`)}
 if(E.db){const h=(E.db==='A'?J.af:J.an)[2],x=f1(h[0]),y=f1(h[1]);s.push(`<g transform="rotate(${E.dbA||0} ${x} ${y})"><rect x="${f1(h[0]-9)}" y="${f1(h[1]-2.5)}" width="18" height="5" rx="2" fill="#8f8a82"/><rect x="${f1(h[0]-11)}" y="${f1(h[1]-6)}" width="5" height="12" rx="1.5" fill="#c9a46a"/><rect x="${f1(h[0]+6)}" y="${f1(h[1]-6)}" width="5" height="12" rx="1.5" fill="#c9a46a"/></g>`)}
 return s.join('')}
function frame(E,P,J0){let J=joints(P);
 if(E.gl!==false){let lo=-1e9;allPts(J).forEach(([p,r])=>{if(p[1]+r>lo)lo=p[1]+r});J=shift(J,0,FY-lo-(P.lift||0))}
 if(E.an&&J0){const [k,i]=E.an.split('.'),g=JJ=>JJ[k][+i];J=shift(J,g(J0)[0]-g(J)[0],0)}
 return J}
function env(E){let s='';
 if(E.box)s+=`<rect x="${E.box[0]}" y="${E.box[1]}" width="${E.box[2]}" height="${FY-E.box[1]}" rx="3" fill="#34343c" stroke="#4a4a54"/>`;
 if(E.block)s+=`<rect x="${E.block[0]}" y="${FY-E.block[1]}" width="${E.block[2]||18}" height="${E.block[1]}" rx="2" fill="#3d5277"/>`;
 if(E.wall)s+=`<rect x="${E.wall}" y="24" width="9" height="${FY-24}" rx="2" fill="#303038"/>`;
 return s}
function scene(E,P,J0){const J=frame(E,P,J0),xs=allPts(J).map(([p])=>p[0]),lo=Math.min(...xs),hi=Math.max(...xs);
 return `<ellipse cx="${f1((lo+hi)/2)}" cy="${FY+2}" rx="${f1(Math.max(20,(hi-lo)/2+6))}" ry="3.5" fill="#000" opacity=".4"/>`+env(E)+drawJ(J,P,E.hl)+props(E,P,J)}
/* 키프레임 재생: f=[자세…], d=이동 시간(ms, 숫자 또는 배열), w=멈춤(ms, 숫자 또는 배열), pp=왕복 */
function timeline(E){const n=E.f.length,seq=[];let T=0;
 const loop=E.pp?[...Array(n).keys(),...[...Array(n).keys()].slice(1,-1).reverse()]:[...Array(n).keys()];
 loop.forEach((i,j)=>{const nx=loop[(j+1)%loop.length],hold=Array.isArray(E.w)?E.w[j%E.w.length]:(E.w===undefined?350:E.w),move=Array.isArray(E.d)?E.d[j%E.d.length]:(E.d||900);
  if(hold)seq.push({a:i,b:i,s:T,e:T+hold});T+=hold;seq.push({a:i,b:nx,s:T,e:T+move});T+=move});return {seq,T}}
const ease=k=>.5-.5*Math.cos(Math.PI*k);
function poseAt(E,ms){const tl=E._tl||(E._tl=timeline(E)),t=((ms%tl.T)+tl.T)%tl.T;
 const g=tl.seq.find(x=>t>=x.s&&t<x.e)||tl.seq[0];if(g.a===g.b)return E.f[g.a];
 return lerpPose(E.f[g.a],E.f[g.b],ease((t-g.s)/(g.e-g.s)))}
/* 동작 전체가 들어가도록 화면을 자동으로 맞춤(누운 자세도 크게 보이게) */
function vbox(A,mx){if(A._vb)return mx?A._vbm:A._vb;const tl=A._tl||(A._tl=timeline(A)),J0=frame(A,A.f[0]);let x0=1e9,x1=-1e9,y0=1e9;
 const add=P=>{const J=frame(A,P,J0);allPts(J).forEach(([p,r])=>{x0=Math.min(x0,p[0]-r-3);x1=Math.max(x1,p[0]+r+3);y0=Math.min(y0,p[1]-r-3)});if(P.ball){const h=(A.ballA?J.af:J.an)[2];y0=Math.min(y0,h[1]+P.ball[1]-8)}};
 A.f.forEach(add);for(let t=0;t<tl.T;t+=tl.T/24)add(poseAt(A,t));
 if(A.box){x0=Math.min(x0,A.box[0]-4);x1=Math.max(x1,A.box[0]+A.box[2]+4);y0=Math.min(y0,A.box[1]-4)}
 if(A.wall){x0=Math.min(x0,A.wall-4);x1=Math.max(x1,A.wall+13)}if(A.block){x0=Math.min(x0,A.block[0]-4);x1=Math.max(x1,A.block[0]+(A.block[2]||18)+4)}
 let y1=FY+9,h=Math.max(y1-y0,96),w=x1-x0;const asp=1.22;if(w/h<asp)w=h*asp;else h=w/asp;
 const cx=(x0+x1)/2;y0=y1-h;x0=cx-w/2;
 A._vb=[x0,y0,w,h].map(f1).join(' ');A._vbm=[240-x0-w,y0,w,h].map(f1).join(' ');return mx?A._vbm:A._vb}
const floor=`<rect x="-200" y="${FY}" width="640" height="5" rx="2.5" fill="${C.mat}"/>`;
const svgOpen=(A,mx,cls,st,extra)=>`<svg viewBox="${vbox(A,mx)}" class="${cls||''}" style="${st||''}" ${extra||''}>${floor}`;
const getA=E=>E&&(typeof E.anim==='string'?FXE[E.anim]:E);
function fxStatic(id,cls,st,mx){const E=FXE[id];if(!E)return '';const A=getA(E),J0=frame(A,A.f[0]),pk=A.f[A.peak===undefined?Math.min(1,A.f.length-1):A.peak];
 const g=s=>(mx?`<g transform="translate(240,0) scale(-1,1)">`:'<g>')+s+'</g>';
 return svgOpen(A,mx,cls,st)+g(`<g opacity=".22">${scene(A,A.f[0],J0)}</g>`+scene(A,pk,J0))+'</svg>'}
function fxLive(id,cls,st,mx){const A=getA(FXE[id]);if(!A)return '';return svgOpen(A,mx,cls,st,`data-fx="${id}"${mx?' data-mx="1"':''}`)+'<g></g></svg>'}
let raf=0,t0=0,last=0;
function tick(now){const els=document.querySelectorAll('svg[data-fx]');if(!els.length){raf=0;return}
 if(!t0)t0=now;
 if(now-last>=30){last=now;els.forEach(el=>{const A=getA(FXE[el.dataset.fx]);if(!A||!A.f)return;
  if(!A._J0)A._J0=frame(A,A.f[0]);
  el.lastElementChild.outerHTML=(el.dataset.mx?`<g transform="translate(240,0) scale(-1,1)">`:'<g>')+scene(A,poseAt(A,now-t0),A._J0)+'</g>'})}
 raf=requestAnimationFrame(tick)}
function fxRun(){if(!raf)raf=requestAnimationFrame(tick)}
/* 정면 자세 좌우 뒤집기 */
function MF(P){const r=JSON.parse(JSON.stringify(P)),fa=v=>180-v;
 r.x=240-P.x;r.t=fa(P.t);r.h=fa(P.h);delete r.a;delete r.A;delete r.l;delete r.L;
 if(P.a)r.A=P.a.map(fa);if(P.A)r.a=P.A.map(fa);if(P.l)r.L=P.l.map(fa);if(P.L)r.l=P.L.map(fa);
 if(P.s){r.s={};for(const n in P.s){const m={l:'L',L:'l',a:'A',A:'a'}[n[0]];r.s[m?m+n.slice(1):n]=P.s[n]}}
 if(P.k){r.k={};const mp={l:'L',L:'l',a:'A',A:'a'};for(const n in P.k){const v=P.k[n];r.k[mp[n]]=[240-v[0],v[1],-(v[2]===undefined?1:v[2])];if(v[3]!==undefined)r.k[mp[n]][3]=fa(v[3])}}
 if(P.so)r.so=[-P.so[0],P.so[1]];if(P.ball)r.ball=[-P.ball[0],P.ball[1]];
 return r}
const O=(b,x)=>{const r=JSON.parse(JSON.stringify(b));for(const k in x){if((k==='k'||k==='s')&&r[k]&&x[k])r[k]=Object.assign(r[k],JSON.parse(JSON.stringify(x[k])));else r[k]=JSON.parse(JSON.stringify(x[k]))}return r};
const FXE={};
window.FX={FXE,fxStatic,fxLive,fxRun,scene,frame,joints,poseAt,lerpPose,MF,O,L,FY,getA};
})();

/* ════ 기능성 운동 화면 (프로그램 목록 → 상세 → 따라하기) ════ */
(function(){
const css=`.fxc{background:#ffffff06;border:1px solid #ffffff0f;border-radius:16px;padding:12px;margin-bottom:10px}
.fxp{display:flex;gap:12px;align-items:center;cursor:pointer}.fxp svg{width:92px;height:76px;flex:none;border-radius:12px;background:#0e0e11}
.fxp b{display:block;font-size:15px;line-height:1.3}.fxsrc{font-size:11.5px;color:var(--sub);margin:4px 0 12px}.fxsrc a{color:var(--acc)}
.fxe{display:flex;gap:12px;align-items:flex-start}.fxe svg{width:128px;height:105px;flex:none;border-radius:12px;background:#0e0e11}
.fxe .n{font-weight:700;font-size:15px}.fxdose{display:inline-block;margin:4px 0 6px;padding:2px 9px;border-radius:99px;background:#d6b47c22;color:var(--acc);font-size:12px;font-weight:700}
.fxe ol,.fxbig ol{margin:0 0 0 18px;font-size:13px;line-height:1.55;color:var(--txt)}.fxe ol li,.fxbig ol li{margin-bottom:2px}
.fxcue{font-size:12.5px;color:#9fd8b8;margin-top:6px;line-height:1.5}.fxwarn{font-size:12.5px;color:#f0a090;margin-top:4px;line-height:1.5}
.fxbig svg{width:100%;height:auto;aspect-ratio:1.22;border-radius:18px;background:#0e0e11;display:block}
#fxplay{position:fixed;inset:0;z-index:40;background:#09090b;display:none;flex-direction:column;padding:calc(10px + env(safe-area-inset-top)) 16px calc(14px + env(safe-area-inset-bottom));overflow:auto}
#fxplay.on{display:flex}#fxplay .top{display:flex;align-items:center;gap:10px;margin-bottom:8px}#fxplay .top .t{flex:1;min-width:0;font-size:13px;color:var(--sub);white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
#fxplay .bar{height:4px;border-radius:9px;background:#ffffff12;overflow:hidden;margin-bottom:12px}#fxplay .bar i{display:block;height:100%;background:var(--gold)}
#fxplay .stage{position:relative}#fxplay .stage svg{width:100%;height:auto;max-height:42vh;aspect-ratio:1.22;border-radius:20px;background:#0e0e11;display:block}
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
 ${list.map(p=>`<div class="fxc fxp" onclick="fxProg('${p.id}')">${FX.fxLive(p.it[0][0])}<div style="min-width:0;flex:1"><b>${esc(p.name)}</b><div class="sub" style="font-size:12px;margin-top:3px;line-height:1.45">${esc(p.desc)}</div><div class="sub" style="font-size:11.5px;margin-top:5px;color:var(--acc)">${p.it.length}동작 · 약 ${estMin(p)}분${lastFx(p.id)}</div></div></div>`).join('')}
 <div class="sub" style="font-size:11px;line-height:1.5;margin-top:4px">※ 유튜브 「데스런 윤현용의 기능성운동」 채널 영상의 동작 구성·순서·횟수를 따랐고, 설명은 앱에서 따라 하기 쉽게 새로 정리했어요. 통증이 심해지면 중단하고 전문가와 상담하세요.</div>`);FX.fxRun()};
function lastFx(id){for(let i=S.logs.length-1;i>=0;i--)if(S.logs[i].fx===id){const d=S.logs[i].date;return ` · 마지막 ${d===today()?'오늘':d.slice(5).replace('-','/')}`}return ''}
const exCard=(it,i)=>{const e=E(it[0]);return `<div class="fxc fxe" onclick="fxEx('${it[0]}')">${FX.fxLive(it[0])}<div style="min-width:0;flex:1"><div class="n">${i+1}. ${esc(e.n)}</div><span class="fxdose">${doseTxt(it,e)}</span><div class="sub" style="font-size:12.5px;line-height:1.45">${esc(e.how[0])}</div><div class="sub" style="font-size:11.5px;margin-top:4px;color:var(--acc)">ⓘ 자세 자세히</div></div></div>`};
window.fxProg=function(id){const p=P(id);
 openModal(`<div class="row between"><button class="x" onclick="openFx()">‹ 목록</button><button class="x" onclick="closeModal()">✕</button></div>
 <h3 style="margin:4px 0 2px">${esc(p.name)}</h3><div class="sub" style="font-size:12.5px">${esc(p.desc)} · 약 ${estMin(p)}분</div>${credit(p)}
 <button class="btn" style="margin-bottom:14px" onclick="fxStart('${id}')">▶ 따라하기 시작</button>
 ${p.it.map(exCard).join('')}`);FX.fxRun()};
window.fxEx=function(k,back){const e=E(k),p=FXPROG.find(p=>p.it.some(it=>it[0]===k));
 openModal(`<div class="row between"><button class="x" onclick="${p?`fxProg('${p.id}')`:'closeModal()'}">‹ 뒤로</button><button class="x" onclick="closeModal()">✕</button></div>
 <h3 style="margin:4px 0 10px">${esc(e.n)}</h3><div class="fxbig">${FX.fxLive(k)}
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
 <div class="stage">${FX.fxLive(showK,'','',mx)}${sideTxt?`<div class="side">${sideTxt}</div>`:''}</div>
 <h2>${esc(e.n)}</h2><div class="sub" style="font-size:13px">${[setTxt,doseTxt(p.it[c.ii],e)].filter(Boolean).join(' · ')}</div>
 ${isW?(c.sec?`<div class="big" id="fxt">${fmt(R.left)}</div><div class="lbl">초 남음 ${R.paused?'· 일시정지':''}</div>`:`<div class="big">${c.reps}<span style="font-size:22px">회</span></div><div class="lbl">다 하면 ‘완료’를 눌러요</div>`)
  :`<div class="big rest" id="fxt">${fmt(R.left)}</div><div class="lbl rest">${head}${R.paused?' · 일시정지':''}</div>`}
 <div class="bar" style="margin:10px 0 0;height:3px"><i id="fxbar2" style="width:0%;background:${isW?'var(--gold)':'#7fa8d8'}"></i></div>
 <div class="ctl"><button class="btn ghost" onclick="fxPrev()">⏮</button><button class="btn ghost" onclick="fxPause()">${R.paused?'▶':'⏸'}</button>${isW&&!c.sec?`<button class="btn" style="flex:2" onclick="fxNext()">✓ 완료</button>`:`<button class="btn ${isW?'ghost':''}" style="flex:2" onclick="fxNext()">${isW?'⏭ 다음':'▶ 바로 시작'}</button>`}</div>
 <div class="det fxbig"><ol>${e.how.map(s=>`<li>${esc(s)}</li>`).join('')}</ol>${e.cue&&e.cue.length?`<div class="fxcue">✓ ${e.cue.map(esc).join('<br>✓ ')}</div>`:''}${e.warn?`<div class="fxwarn">⚠ ${esc(e.warn)}</div>`:''}</div>
 <div class="fxsrc" style="margin-top:10px">📺 <a href="${p.url}" target="_blank" rel="noopener">원본 영상 · 데스런 윤현용의 기능성운동</a></div>`;
 FX.fxRun()}
})();
