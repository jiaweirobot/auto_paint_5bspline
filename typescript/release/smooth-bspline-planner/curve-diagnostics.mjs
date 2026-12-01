// Display-only diagnostics: analytic spline derivatives, approximate arc length.
export function evaluate(points,knots,p,u){
 const span=u>=1?points.length-1:knots.findIndex(v=>v>u)-1;
 const d=points.slice(span-p,span+1).map(q=>({...q}));
 for(let r=1;r<=p;r++)for(let j=p;j>=r;j--){const i=span-p+j,den=knots[i+p-r+1]-knots[i],a=den?(u-knots[i])/den:0;d[j]={x:(1-a)*d[j-1].x+a*d[j].x,y:(1-a)*d[j-1].y+a*d[j].y};}return d[p];
}
export function geometrySamples(points,p,count=1601){
 const n=points.length,k=Array.from({length:n+p+1},(_,i)=>i<=p?0:i>=n?1:(i-p)/(n-p));
 const levels=[{points,knots:k,p}];
 for(let order=1;order<=3;order++){const prev=levels[order-1];levels.push({points:prev.points.slice(1).map((v,i)=>{const f=prev.p/(prev.knots[i+prev.p+1]-prev.knots[i+1]);return{x:f*(v.x-prev.points[i].x),y:f*(v.y-prev.points[i].y)};}),knots:prev.knots.slice(1,-1),p:prev.p-1});}
 let arc=0,previous;return Array.from({length:count},(_,i)=>{const u=i/(count-1),[v0,v,a,j]=levels.map(l=>evaluate(l.points,l.knots,l.p,u));if(previous)arc+=Math.hypot(v0.x-previous.x,v0.y-previous.y);previous=v0;const q=v.x*v.x+v.y*v.y,c=v.x*a.y-v.y*a.x,z=v.x*a.x+v.y*a.y,w=v.x*j.y-v.y*j.x;return{u,...v0,s:arc,speed:Math.sqrt(q),curvature:q>1e-12?c/q**1.5:null,rate:q>1e-12?w/q**2-3*c*z/q**3:null};});
}
export function drawMetric(svg,data,key,color,unit,limit=5){
 svg.replaceChildren();svg.setAttribute('viewBox','0 0 560 190');
 const add=(tag,attrs,text)=>{const e=document.createElementNS('http://www.w3.org/2000/svg',tag);Object.entries(attrs).forEach(([k,v])=>e.setAttribute(k,String(v)));if(text!==undefined)e.textContent=text;svg.append(e);return e;};
 const peak=data.reduce((m,p)=>Number.isFinite(p[key])?Math.max(m,Math.abs(p[key])):m,0),range=Math.max(peak*1.2,.001),L=data.at(-1).s||1,x=s=>65+s/L*470,y=v=>90-v/range*57;
 const fmt=v=>Math.abs(v)<1e-10?'0':Number(v.toPrecision(4)).toString();
 for(let i=0;i<=4;i++){const s=L*i/4;add('line',{x1:x(s),x2:x(s),y1:32,y2:148,stroke:'#e4e9f0'});add('text',{x:x(s),y:165,'text-anchor':'middle',fill:'#53647a','font-size':11},fmt(s));}
 for(const v of [-range,0,range]){add('line',{x1:65,x2:535,y1:y(v),y2:y(v),stroke:v===0?'#acbacb':'#e4e9f0'});add('text',{x:58,y:y(v)+4,'text-anchor':'end',fill:'#53647a','font-size':11},fmt(v));}
 add('text',{x:8,y:17,fill:color,'font-size':12},unit);add('text',{x:535,y:185,'text-anchor':'end',fill:'#53647a','font-size':11},'弧长 s (m)');
 add('text',{x:535,y:17,'text-anchor':'end',fill:'#b85528','font-size':11},range<limit?'上限 ±'+limit+'（图外 · 自动缩放）':'虚线：上限 ±'+limit);
 if(range>=limit)for(const v of [-limit,limit])add('line',{x1:65,x2:535,y1:y(v),y2:y(v),stroke:'#c65a35','stroke-dasharray':'5 4'});
 let path='',active=false;for(const p of data){if(!Number.isFinite(p[key])){active=false;continue;}path+=(active?'L':'M')+x(p.s).toFixed(3)+','+y(p[key]).toFixed(3);active=true;}add('path',{d:path,fill:'none',stroke:color,'stroke-width':2,'data-series':key});
 svg.dataset.peak=String(peak);svg.dataset.drawn='true';return peak;
}
