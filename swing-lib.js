/* ball tracer core: 1) find the ball sitting still that vanishes at impact  2) follow it with a real-flight path model */
const TR={
 shift(a,b,w,h){ // whole-picture movement between two frames (handheld phones)
  const s=Math.max(4,Math.round(Math.max(w,h)/160)),W=w/s|0,H=h/s|0,sm=g=>{const o=new Float32Array(W*H);for(let y=0;y<H;y++)for(let x=0;x<W;x++){let v=0;for(let j=0;j<s;j+=2)for(let i=0;i<s;i+=2)v+=g[(y*s+j)*w+x*s+i];o[y*W+x]=v/((s+1>>1)**2)}return o};
  const A=a.sm||(a.sm=sm(a.g)),B=b.sm||(b.sm=sm(b.g)),cost=(dx,dy)=>{let e=0,n=0;for(let y=6;y<H-6;y+=2)for(let x=6;x<W-6;x+=2){e+=Math.min(25,Math.abs(A[y*W+x]-B[(y+dy)*W+x+dx]));n++}return e/n};
  let bx=0,by=0,bc=cost(0,0);const c0=bc;for(let it=0;it<6;it++){let m=false;for(const[i,j]of[[1,0],[-1,0],[0,1],[0,-1]]){const X=bx+i,Y=by+j;if(Math.abs(X)>5||Math.abs(Y)>5)continue;const c=cost(X,Y);if(c<bc-.02){bc=c;bx=X;by=Y;m=true}}if(!m)break}
  // fine step at full size on textured blocks
  let vx=[],vy=[];const R=s,P=12,g=a.g,q=b.g;for(let gy=1;gy<9;gy++)for(let gx=1;gx<9;gx++){const cx=w*gx/9|0,cy=h*gy/9|0;if(cx<P+6*s+R||cy<P+6*s+R||cx>w-P-6*s-R||cy>h-P-6*s-R)continue;let mn=255,mx=0;for(let j=-P;j<=P;j+=3)for(let i=-P;i<=P;i+=3){const v=g[(cy+j)*w+cx+i];if(v<mn)mn=v;if(v>mx)mx=v}if(mx-mn<40)continue;
   let B0=1e9,X=0,Y=0,s0=0;for(let dy=-R;dy<=R;dy++)for(let dx=-R;dx<=R;dx++){let e=0;const ox=bx*s+dx,oy=by*s+dy;for(let j=-P;j<=P;j+=3)for(let i=-P;i<=P;i+=3)e+=Math.abs(g[(cy+j)*w+cx+i]-q[(cy+j+oy)*w+cx+i+ox]);if(e<B0){B0=e;X=ox;Y=oy}}if(B0/81<12){vx.push(X);vy.push(Y)}}
  if(vx.length<5)return[bx*s,by*s];const md=v=>v.sort((p,q)=>p-q)[v.length>>1];return[md(vx),md(vy)]},
 rest(F,w,h,lim=8,box=null){ // F: coarse frames {t,g,ox,oy}; places where a small bright spot sits, then is gone for good
  const S=Math.max(w,h),r=Math.max(3,Math.round(S/190)),n=F.length,hits=[];
  const val=(f,x,y)=>{x+=f.ox;y+=f.oy;return x<0||y<0||x>=w||y>=h?-1:f.g[y*w+x]};
  const con=(f,x,y)=>{ // centre minus surroundings
   let c=0;for(let j=-1;j<2;j++)for(let i=-1;i<2;i++)c+=val(f,x+i,y+j);c/=9;let mx=0,sum=0;for(let a=0;a<12;a++){const v=val(f,x+Math.round(r*Math.cos(a*.5236)),y+Math.round(r*Math.sin(a*.5236)));sum+=v;if(v>mx)mx=v}return[c-sum/12,sum/12,c-mx]};
  const PRE=5,POST=5;
  for(let k=3;k<n-2;k++){const a=F.slice(Math.max(0,k-PRE),k),b=F.slice(k+1,k+1+POST);if(a.length<3||b.length<2)continue;const l=a[a.length-1],l2=a[a.length-3],q=b[0];
   const bx=box||{x0:w*.06,x1:w*.94,y0:h*.4,y1:h-r-3},X0=Math.max(r+2,Math.round(bx.x0)),X1=Math.min(w-r-2,bx.x1),Y0=Math.max(r+2,Math.round(bx.y0)),Y1=Math.min(h-r-2,bx.y1),lo=box?.6:1;
   if(box&&(l.t<box.t0||q.t>box.t1))continue;
   for(let y=Y0;y<Y1;y++)for(let x=X0;x<X1;x++){if(box&&Math.abs(x-box.cx)<box.gap)continue;
    const c=val(l,x,y);if(c<60)continue;const d=val(q,x,y);if(c-d<14*lo)continue;if(c<val(l,x+1,y)||c<val(l,x-1,y)||c<val(l,x,y+1)||c<val(l,x,y-1))continue;if(Math.abs(c-val(l2,x,y))>32)continue;
    let ok=0,sc=0,ring=0;for(const f of a){const[z,m,e]=con(f,x,y);if(z>11*lo&&e>-6){ok++;sc+=z;ring+=m}}if(ok<Math.min(a.length,box?3:PRE-1))continue;sc/=ok;ring/=ok;
    let bad=0,rb=0,rc=0;for(const f of b){const[z,m]=con(f,x,y);if(z>sc*.45)bad++;rb+=m;rc+=z}if(bad>(box&&b.length>3?1:0)||con(b[b.length-1],x,y)[0]>sc*.45)continue;rb/=b.length;if(Math.abs(rb-ring)>(box?30:22))continue;
    hits.push({x,y,k,t:l.t,t1:q.t,s:Math.min(sc,60)*(1-Math.abs(rb-ring)/45)*(box?1.2-Math.abs(l.t-box.ti):1)*(box?1:1-Math.abs(x/w-.5)*.6),con:sc})}}
  hits.sort((p,q)=>q.s-p.s);const out=[];for(const c of hits){if(out.some(o=>Math.hypot(o.x-c.x,o.y-c.y)<r*1.5))continue;out.push(c);if(out.length>=lim)break}return out},
 gone(F,w,h,box,lim=5){ // what small bright spot was on the ground before impact and isn't after it (averaged over several frames)
  const pre=F.filter(f=>f.t>box.ti-.55&&f.t<box.ti-.1),post=F.filter(f=>f.t>box.ti+.22&&f.t<box.ti+.8);if(pre.length<3||post.length<3)return[];
  const pick=(a,n)=>a.length<=n?a:[...Array(n)].map((_,i)=>a[Math.round(i*(a.length-1)/(n-1))]),X0=Math.max(12,box.x0|0),X1=Math.min(w-12,box.x1|0),Y0=Math.max(12,box.y0|0),Y1=Math.min(h-12,box.y1|0),W=X1-X0,H=Y1-Y0;if(W<8||H<8)return[];
  const med=fs=>{const o=new Float32Array(W*H),v=[];for(let y=0;y<H;y++)for(let x=0;x<W;x++){let n=0;for(const f of fs){const X=x+X0+f.ox,Y=y+Y0+f.oy;v[n++]=X<0||Y<0||X>=w||Y>=h?0:f.g[Y*w+X]}v.length=n;v.sort((a,b)=>a-b);o[y*W+x]=n&1?v[n>>1]:(v[n/2]+v[n/2-1])/2}return o};
  const A=med(pick(pre,9)),B=med(pick(post,9)),out=[];
  for(const r of[Math.max(3,box.d*.95),Math.max(4,box.d*1.5)]){const R=Math.ceil(r)+1,ang=[...Array(12)].map((_,i)=>[Math.round(r*Math.cos(i*.5236)),Math.round(r*Math.sin(i*.5236))]);
   const con=(I,x,y)=>{let c=0;for(let j=-1;j<2;j++)for(let i=-1;i<2;i++)c+=I[(y+j)*W+x+i];c/=9;let s=0,mx=0;for(const[i,j]of ang){const v=I[(y+j)*W+x+i];s+=v;if(v>mx)mx=v}return[c-s/12,s/12,c-mx]};
   for(let y=R;y<H-R;y++)for(let x=R;x<W-R;x++){if(Math.abs(x+X0-box.cx)<box.gap)continue;const i=y*W+x,c=A[i];if(c-B[i]<8||c<A[i+1]||c<A[i-1]||c<A[i+W]||c<A[i-W])continue;const[a,m,e]=con(A,x,y);if(a<6||e<-3)continue;const[b,n]=con(B,x,y);if(b>a*.5||Math.abs(m-n)>28)continue;out.push({x:x+X0,y:y+Y0,t:box.ti-.1,t1:box.ti+.22,s:(a-Math.max(0,b))*(1-Math.abs(m-n)/40)})}}
  out.sort((a,b)=>b.s-a.s);const u=[];for(const c of out){if(u.some(o=>Math.hypot(o.x-c.x,o.y-c.y)<box.d*2))continue;u.push(c);if(u.length>=lim)break}return u},
 cands(p,c,q,w,h){ // small moving spots in frame c; same sign of change against both neighbours
  const m=new Int16Array(w*h),out=[],g=c.g,A=p.g,B=q.g,ax=p.ox-c.ox,ay=p.oy-c.oy,bx=q.ox-c.ox,by=q.oy-c.oy,M=12;
  const y0=Math.max(1,1-ay,1-by),y1=Math.min(h-1,h-1-ay,h-1-by),x0=Math.max(1,1-ax,1-bx),x1=Math.min(w-1,w-1-ax,w-1-bx);
  for(let y=y0;y<y1;y++)for(let x=x0,i=y*w+x0;x<x1;x++,i++){const d=g[i]-A[(y+ay)*w+x+ax],e=g[i]-B[(y+by)*w+x+bx];if(d>7&&e>7)m[i]=Math.min(d,e);else if(d<-7&&e<-7)m[i]=Math.max(d,e)}
  const st=[],L=Math.max(w,h)*.04;
  for(let i=0;i<m.length;i++){if(!m[i])continue;const sg=m[i]>0;st.push(i);let v=Math.abs(m[i]),pk=0,k=0,sx=0,sy=0,sv=0,l=w,r=0,t=h,b=0;m[i]=0;const vs=[v];st.length=1;let vi=[v];
   while(st.length){const u=st.pop(),z=vi.pop(),x=u%w,y=(u/w)|0;k++;sx+=x*z;sy+=y*z;sv+=z;if(z>pk)pk=z;if(x<l)l=x;if(x>r)r=x;if(y<t)t=y;if(y>b)b=y;
    for(let dy=-1;dy<2;dy++)for(let dx=-1;dx<2;dx++){const n=u+dy*w+dx,q=m[n];if(q&&(q>0)===sg){m[n]=0;st.push(n);vi.push(Math.abs(q))}}}
   if(pk<M||k<2||r-l>L||b-t>L||k>L*L*.5)continue;out.push({x:sx/sv+-c.ox,y:sy/sv-c.oy,k,pk,sg})}
  out.sort((a,b)=>b.pk*Math.min(4,Math.sqrt(b.k))-a.pk*Math.min(4,Math.sqrt(a.k)));return out.slice(0,140)},
 K:.3,
 tau(t){return t<=0?0:Math.log(1+this.K*t)/this.K},
 at(m,t){const T=this.tau(t-m.t0),d=1+m.b*T;return{x:m.x0+(m.p*T)/d,y:m.y0+(m.r*T+m.s*T*T)/d}}, // straight-from-the-tee 3D flight seen by one camera
 calm(F,t0,w,h){ // drop spots that were already flickering in the same place before impact
  const G=4,pre=new Map(),key=(x,y)=>(x/G|0)*9999+(y/G|0),P=F.filter(f=>f.t<t0-.03);if(P.length<4)return;P.forEach((f,i)=>{for(const c of f.c)for(let a=-1;a<2;a++)for(let b=-1;b<2;b++){const k=key(c.x+a*G,c.y+b*G);let s=pre.get(k);if(!s)pre.set(k,s=new Set());s.add(i)}});
  const lim=Math.max(3,P.length*.2);for(const f of F)if(f.t>=t0-.03){f.c=f.c.filter(c=>(pre.get(key(c.x,c.y))?.size||0)<lim);f.grid=null}},
 flight(F,seed,w,h,ppm,lat=.45){ // F: dense frames from just before impact, each with .c
  const S=Math.max(w,h),fr=F.filter(f=>f.t>(seed.wide?Math.min(seed.t0,seed.wide-.2):seed.t0)+1e-3&&f.t<seed.t0+3.2);if(fr.length<6)return null;const dt=fr[1].t-fr[0].t;
  const G=S/28;for(const f of fr)if(!f.grid){f.grid=new Map();for(const c of f.c){const k=(c.x/G|0)+','+(c.y/G|0);(f.grid.get(k)||f.grid.set(k,[]).get(k)).push(c)}}
  const near=(f,x,y,R)=>{let b=null,d=R,n=0;const X=x/G|0,Y=y/G|0;for(let j=-1;j<2;j++)for(let i=-1;i<2;i++){const a=f.grid.get((X+i)+','+(Y+j));if(a)for(const c of a){n++;const e=Math.hypot(c.x-x,c.y-y);if(e<d){d=e;b=c}}}return[b,d,n]};
  const evalM=m=>{let sc=0,n=0,miss=0,last=0,pts=[];let best=0,bn=0,bl=0;
   for(let i=0,k0=-1;i<fr.length;i++){const f=fr[i];if(f.t<=m.t0)continue;if(k0<0)k0=i;const q=this.at(m,f.t);if(q.x<2||q.y<2||q.x>w-2||q.y>h-2)break;const q2=this.at(m,f.t+dt),v=Math.hypot(q2.x-q.x,q2.y-q.y),R=Math.min(S*.016,2.2+v*.13);const[c,d,N]=near(f,q.x,q.y,R);
    if(c){const pr=Math.min(.7,(N+.6)*Math.PI*(d+1.2)**2/(9*G*G));sc+=Math.min(4.2,-Math.log(pr));n++;miss=0;pts.push({t:f.t,x:c.x,y:c.y,d,i})}else{sc-=i-k0<3?.5:1.1;miss++}
    if(sc>best){best=sc;bn=n;bl=pts.length}if(miss>9&&n>3)break}
   return{score:best,n:bn,pts:pts.slice(0,bl)}};
  const refit=(m,pts)=>{ // least squares with b,r,s,p
   let A=[...Array(4)].map(()=>new Float64Array(5));const add=(row,y,wt)=>{for(let i=0;i<4;i++){for(let j=0;j<4;j++)A[i][j]+=wt*row[i]*row[j];A[i][4]+=wt*row[i]*y}};
   for(const q of pts){const T=this.tau(q.t-m.t0),wt=1/(1+m.b*T)**2;add([-(q.x-m.x0)*T,T,0,0],q.x-m.x0,wt);add([-(q.y-m.y0)*T,0,T,T*T],q.y-m.y0,wt)}
   const s0=ppm*4.9*.6;A[3][3]+=.15*.25;A[3][4]+=.15*.25*s0;
   for(let i=0;i<4;i++){let p=i;for(let j=i+1;j<4;j++)if(Math.abs(A[j][i])>Math.abs(A[p][i]))p=j;[A[i],A[p]]=[A[p],A[i]];if(Math.abs(A[i][i])<1e-9)return null;for(let j=0;j<4;j++)if(j!==i){const k=A[j][i]/A[i][i];for(let l=i;l<5;l++)A[j][l]-=k*A[i][l]}}
   const[b,p,r,s]=[0,1,2,3].map(i=>A[i][4]/A[i][i]);return{...m,b,p,r,s}};
  const sane=m=>m.b>.4&&m.b<40&&m.r<0&&m.s>0&&m.s<ppm*4.9*2.2&&-m.r/m.b<h*1.6&&-m.r*lat*1.1>Math.abs(m.p)&&(!seed.tap||(q=>Math.hypot(q.x-seed.tap.x,q.y-seed.tap.y)<seed.tap.r)(this.at(m,seed.tap.t)));
  let top=[];const times=[0,.35,.7].map(k=>seed.t0+k*dt);if(seed.wide){const g=Math.max(dt/2,1/60);for(let t=seed.wide-.2;t<seed.wide+.2;t+=g)if(Math.abs(t-seed.t0)>g)times.push(t)}
  for(const t0 of times){const early=fr.filter(f=>f.t>t0+1e-3).slice(0,Math.ceil(.75/dt));
   for(let i=0;i<Math.min(8,early.length-2);i++)for(const g of[2,3,5,8]){const A=early[i],B=early[i+g];if(!B)continue;const Ta=this.tau(A.t-t0),Tb=this.tau(B.t-t0);if(Ta<=0)continue;
    for(const a of A.c){const ay=a.y-seed.y,ax=a.x-seed.x;if(ay>-S*.008||Math.abs(ax)>-ay*lat+6)continue;
     for(const b of B.c){const by=b.y-seed.y,bx=b.x-seed.x;if(by>ay-S*.002||Math.abs(bx)>-by*lat+6)continue;
      for(const gs of[.35,.8]){const s=ppm*4.9*gs; // y(1+bT)=rT+sT^2
       const a1=-ay*Ta,b1=Ta,c1=ay-s*Ta*Ta,a2=-by*Tb,b2=Tb,c2=by-s*Tb*Tb,D=a1*b2-a2*b1;if(Math.abs(D)<1e-9)continue;const bb=(c1*b2-c2*b1)/D,r=(a1*c2-a2*c1)/D;
       if(bb<.4||bb>40||r>=0)continue;const p1=ax*(1+bb*Ta)/Ta,p2=bx*(1+bb*Tb)/Tb,p=(p1+p2)/2;if(Math.abs(p1-p2)*Tb/(1+bb*Tb)>S*.012)continue;
       const m={x0:seed.x,y0:seed.y,t0,b:bb,p,r,s};if(!sane(m))continue;const e=evalM(m);if(e.n<5)continue;if(top.length<25||e.score>top[top.length-1].score){top.push({...e,m});top.sort((x,y)=>y.score-x.score);if(top.length>25)top.pop()}}}}}}
  let best=null;for(let c of top){for(let k=0;k<5;k++){const m=refit(c.m,c.pts);if(!m||!sane(m))break;const e=evalM(m);if(e.score<=c.score+.01)break;c={...e,m}}if(!best||c.score>best.score)best=c}
  return best},
 impact(F,s,w,h){ // the frame where the resting ball goes: best single step from "ball" to "no ball"
  const v=f=>{let c=0,x=Math.round(s.x)+f.ox,y=Math.round(s.y)+f.oy;if(x<2||y<2||x>w-3||y>h-3)return 0;for(let j=-1;j<2;j++)for(let i=-1;i<2;i++)c+=f.g[(y+j)*w+x+i];return c/9},md=a=>a.sort((p,q)=>p-q)[a.length>>1];
  const G=F.filter(f=>f.t>s.t-.35&&f.t<s.t1+.45),V=G.map(v);if(V.length<6)return s.t;const hi=md(V.filter((_,i)=>G[i].t<=s.t)),lo=md(V.filter((_,i)=>G[i].t>=s.t1)),cap=Math.abs(hi-lo)*.8+1;let b=1e9,k=0;
  for(let c=2;c<V.length-2;c++){let e=0;for(let i=0;i<V.length;i++)e+=Math.min(cap,Math.abs(V[i]-(i<c?hi:lo)));if(e<b){b=e;k=c-1}}return G[k].t}
};
if(typeof module!=='undefined')module.exports=TR;
/* swing phases from body tracking. P: [{t,p:[[x,y,z,vis]*33]}], asp = width/height. Works in units of picture height */
function swingPhases(P,asp){for(const k of[1,2,4,8,14]){const r=phasesAt(k===1?P:P.map(f=>({...f,t:f.t/k})),asp);if(r){for(const q of['tA','tT','tI','tF'])r[q]*=k;r.slow=k;return r}}return null}
function phasesAt(P,asp){
 const Q=P.filter(f=>f.p).map(f=>{const g=i=>({x:f.p[i][0]*asp,y:f.p[i][1]}),m=(a,b)=>({x:(g(a).x+g(b).x)/2,y:(g(a).y+g(b).y)/2});return{t:f.t,f,h:m(15,16),sh:m(11,12),hip:m(23,24),ank:m(27,28),ty:Math.min(g(0).y,g(7).y,g(8).y)}});
 if(Q.length<12)return null;const med=a=>a.slice().sort((x,y)=>x-y)[a.length>>1],H=med(Q.map(q=>q.ank.y-q.ty));if(H<.12)return null;
 // hands: light smoothing
 const S=Q.map((q,i)=>{const a=Q[Math.max(0,i-1)].h,c=Q[Math.min(Q.length-1,i+1)].h;return{t:q.t,x:(a.x+2*q.h.x+c.x)/4/H,y:(a.y+2*q.h.y+c.y)/4/H}});
 let best=null;
 for(let i=1;i<S.length-1;i++){ // a downswing: hands drop fast from shoulder height to hip height, then go up again
  const y=S[i].y,sh=Q[i].sh.y/H,hp=Q[i].hip.y/H;if(y>sh+.13)continue;if(S[i-1].y<y||S[i+1].y<y-.002)continue;
  let j=i,low=i;while(j<S.length&&S[j].t-S[i].t<.75){if(S[j].y>S[low].y)low=j;j++}
  const drop=S[low].y-y,dt=S[low].t-S[i].t;if(drop<.2||S[low].y<hp-.12)continue;let v=0;for(let k=i+1;k<=low;k++)v=Math.max(v,(S[k].y-S[k-1].y)/(S[k].t-S[k-1].t));
  let up=0;for(let k=low;k<S.length&&S[k].t-S[low].t<.8;k++)up=Math.max(up,S[low].y-S[k].y);
  const sc=v+drop*2+Math.min(up,.4)*4;if(!best||sc>best.sc)best={sc,v,top:i,low,up}}
 if(!best)return null;const{top,low}=best;
 // address: last quiet moment before the hands start up
 let ad=top;for(let k=top;k>0&&S[top].t-S[k].t<2.6;k--){ad=k;if(S[k].y>S[low].y-.09&&Math.hypot(S[k].x-S[k-1].x,S[k].y-S[k-1].y)/(S[k].t-S[k-1].t)<.075)break}
 // impact: hands pass back closest to where they were at address, near the low point
 let im=low,bd=9;for(let k=top+1;k<S.length&&S[k].t<=S[low].t+.14;k++){if(S[k].t<S[low].t-.14)continue;const d=Math.hypot(S[k].x-S[ad].x,S[k].y-S[ad].y)+Math.abs(S[k].t-S[low].t)*.3;if(d<bd){bd=d;im=k}}
 let fin=im;for(let k=im;k<S.length&&S[k].t-S[im].t<1.6;k++)if(S[k].y<S[fin].y)fin=k;
 return{H,address:Q[ad].f,top:Q[top].f,impact:Q[im].f,finish:Q[fin].f,v:best.v,up:best.up,sc:best.sc,tA:Q[ad].t,tT:Q[top].t,tI:Q[im].t,tF:Q[fin].t}}
if(typeof module!=='undefined')module.exports=swingPhases;
/* swing measurements from body tracking. Lengths are % of the golfer's nose-to-ankle height, angles in degrees */
function swingView(p,asp){const d=Math.hypot((p[11][0]-p[12][0])*asp,p[11][1]-p[12][1]),t=Math.hypot(((p[11][0]+p[12][0]-p[23][0]-p[24][0])/2)*asp,(p[11][1]+p[12][1]-p[23][1]-p[24][1])/2);return d/t>.48?'Face on':'Down the line'}
function measure(PH,asp,view){
 const g=(f,i)=>({x:f.p[i][0]*asp,y:f.p[i][1]}),mid=(f,a,b)=>{const p=g(f,a),q=g(f,b);return{x:(p.x+q.x)/2,y:(p.y+q.y)/2}},A=PH.address,T=PH.top,I=PH.impact,H=PH.H,deg=180/Math.PI;
 const ang=(a,b,c)=>{const u=[a.x-b.x,a.y-b.y],v=[c.x-b.x,c.y-b.y];return Math.acos(Math.max(-1,Math.min(1,(u[0]*v[0]+u[1]*v[1])/(Math.hypot(...u)*Math.hypot(...v)||1))))*deg};
 const M={tempo:(PH.tT-PH.tA)/Math.max(.05,PH.tI-PH.tT)},head=f=>mid(f,7,8);
 M.headUp=(head(A).y-head(I).y)/H*100; // up is positive
 if(view==='Down the line'){
  const hands=mid(A,15,16),ank=mid(A,27,28),s=Math.sign(hands.x-ank.x)||1; // ball side
  const lean=f=>{const a=mid(f,11,12),b=mid(f,23,24);return Math.atan2((a.x-b.x)*s,b.y-a.y)*deg};
  const seen=(f,ids)=>ids.every(i=>(f.p[i][3]??1)>=.5);
  M.spine=lean(A);M.stand=lean(A)-lean(I);M.spineTop=lean(T)-lean(A);
  M.hips=(mid(I,23,24).x-mid(A,23,24).x)*s/H*100;const kn=f=>(ang(g(f,23),g(f,25),g(f,27))+ang(g(f,24),g(f,26),g(f,28)))/2;if(seen(A,[23,24,25,26,27,28]))M.knee=180-kn(A);
 }else{
  // target side: hands go away from the target in the backswing
  const s=-Math.sign(mid(T,15,16).x-mid(A,23,24).x)||1,L=g(A,27).x*s>g(A,28).x*s?1:0,lead=L?[11,13,15,23]:[12,14,16,24];
  M.sway=-(head(T).x-head(A).x)*s/H*100;M.slide=(head(I).x-head(A).x)*s/H*100;M.leadHip=(g(I,lead[3]).x-g(A,lead[3]).x)*s/H*100;M.hipSway=-(mid(T,23,24).x-mid(A,23,24).x)*s/H*100;
  // the next three are only reported when the joints are clearly in view
  const sure=(f,ids)=>ids.every(i=>(f.p[i][3]??1)>=.6),F=PH.finish,ank=L?27:28;
  if(sure(T,lead.slice(0,3)))M.leadArm=ang(g(T,lead[0]),g(T,lead[1]),g(T,lead[2]));
  if(sure(T,[11,12,23,24])){const a=mid(T,11,12),b=mid(T,23,24);M.reverse=Math.atan2((a.x-b.x)*s,b.y-a.y)*deg}
  if(F&&sure(F,[23,24,ank]))M.finish=(mid(F,23,24).x-g(F,ank).x)*s/H*100;
  M.stance=Math.abs(g(A,27).x-g(A,28).x)/Math.max(.01,Math.abs(g(A,11).x-g(A,12).x));
 }return M}
/* setup check before the swing. F: recent frames [{t,p}]. Returns null unless the golfer is standing still with hands together, as at address */
function setupCheck(F,asp,view,hand){
 const Q=F.filter(f=>f.p&&f.t>F[F.length-1].t-1.1);if(Q.length<10||Q[Q.length-1].t-Q[0].t<.8)return null;
 const p=Q[0].p.map((_,i)=>[0,1,2,3].map(j=>Q.reduce((a,f)=>a+(f.p[i][j]??1),0)/Q.length)),g=i=>({x:p[i][0]*asp,y:p[i][1]}),mid=(a,b)=>({x:(g(a).x+g(b).x)/2,y:(g(a).y+g(b).y)/2}),dist=(a,b)=>Math.hypot(a.x-b.x,a.y-b.y);
 const sh=mid(11,12),hip=mid(23,24),ank=mid(27,28),hands=mid(15,16),H=ank.y-Math.min(g(0).y,g(7).y,g(8).y);if(H<.12)return null;
 const at=f=>({x:(f.p[15][0]+f.p[16][0])/2*asp,y:(f.p[15][1]+f.p[16][1])/2});if(Q.some(f=>dist(at(f),hands)>H*.04))return null; // moving
 if(dist(g(15),g(16))>H*.14||hands.y<sh.y+(hip.y-sh.y)*.6)return null; // not holding a club at address
 const deg=180/Math.PI,faults=[];
 if(view==='Down the line'){
  const s=Math.sign(hands.x-ank.x)||1,spine=Math.atan2((sh.x-hip.x)*s,hip.y-sh.y)*deg;if(spine<8)return null; // just standing
  const ang=(a,b,c)=>{const u=[a.x-b.x,a.y-b.y],v=[c.x-b.x,c.y-b.y];return Math.acos(Math.max(-1,Math.min(1,(u[0]*v[0]+u[1]*v[1])/(Math.hypot(...u)*Math.hypot(...v)||1))))*deg},knee=180-(ang(g(23),g(25),g(27))+ang(g(24),g(26),g(28)))/2;
  if(spine<20)faults.push('Bend a bit more from your hips.');else if(spine>45)faults.push('You’re bent over too far. Stand a little taller.');
  if([25,26].every(i=>p[i][3]>=.5)){if(knee<10)faults.push('Soften your knees a little.');else if(knee>35)faults.push('You’re squatting. Straighten your knees a bit.')}
 }else{
  const width=Math.abs(g(27).x-g(28).x)/Math.max(.01,Math.abs(g(11).x-g(12).x));
  if(width<.8)faults.push('Your feet are close together. Widen your stance.');else if(width>1.9)faults.push('Your feet are very wide. Bring them in a bit.');
  const lead=hand==='L'?12:11,trail=hand==='L'?11:12;if((g(lead).y-g(trail).y)/H>.02)faults.push('Let your back shoulder sit a touch lower than your front one.');
 }
 return{faults,say:faults.length?faults[0]:'Setup looks good. Swing when you’re ready.'}}
if(typeof module!=='undefined')module.exports={swingView,measure,setupCheck};
