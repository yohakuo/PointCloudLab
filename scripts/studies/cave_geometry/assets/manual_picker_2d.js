/* Orthographic inspection of actual catalog points. No interpolation or solver. */
(function(root){
 'use strict';
 const axes=view=>view==='un'?[0,2,1]:view==='vn'?[1,2,0]:[0,1,2];
 function bounds(cloud,view){const a=axes(view),lo=[Infinity,Infinity,Infinity],hi=[-Infinity,-Infinity,-Infinity];for(const p of cloud.uvn_mm)for(let j=0;j<3;j++){lo[j]=Math.min(lo[j],p[a[j]]);hi[j]=Math.max(hi[j],p[a[j]]);}return{lo,hi};}
 function fit(cloud,view,w,h){const b=bounds(cloud,view);return{cx:(b.lo[0]+b.hi[0])/2,cy:(b.lo[1]+b.hi[1])/2,scale:.90*Math.min(w/Math.max(1,b.hi[0]-b.lo[0]),h/Math.max(1,b.hi[1]-b.lo[1]))};}
 function project(p,view,cam,w,h){const a=axes(view);return[w/2+(p[a[0]]-cam.cx)*cam.scale,h/2-(p[a[1]]-cam.cy)*cam.scale,p[a[2]]];}
 const inSlice=(depth,slice)=>!slice.enabled||Math.abs(depth-slice.center)<=slice.width/2;
 function color(c,i,mode){if(mode==='rgb'){const s=c.rgb_hex[i];return[parseInt(s.slice(1,3),16),parseInt(s.slice(3,5),16),parseInt(s.slice(5,7),16)];}const t=Math.max(0,Math.min(1,(c.uvn_mm[i][2]+80)/160));return[Math.round(55+185*t),Math.round(105+65*(1-Math.abs(2*t-1))),Math.round(235-180*t)];}
 function pick(cloud,view,cam,w,h,x,y,slice,radius=10){let best=null,dist=radius*radius,depthMin=Infinity,depthMax=-Infinity,count=0;for(let i=0;i<cloud.uvn_mm.length;i++){const q=project(cloud.uvn_mm[i],view,cam,w,h);if(!inSlice(q[2],slice))continue;const d=(q[0]-x)**2+(q[1]-y)**2;if(d>radius*radius)continue;count++;depthMin=Math.min(depthMin,q[2]);depthMax=Math.max(depthMax,q[2]);if(d<dist||(d===dist&&(best===null||cloud.original_rows[i]<cloud.original_rows[best]))){best=i;dist=d;}}return best===null?null:{index:best,candidates:count,depth_span_mm:depthMax-depthMin,pixel_distance:Math.sqrt(dist),selection_rule:'nearest projected observed point; original-row tie break; not nearest 3D point or confirmed correspondence'};}
 function attach(packet,onPick){const panels={};
  for(const role of ['coarse','fine']){const c=packet.clouds[role],$=suffix=>document.getElementById(role+'-'+suffix),base=$('base'),overlay=$('overlay'),ctx=base.getContext('2d'),ink=overlay.getContext('2d'),w=720,h=520;
   base.width=overlay.width=w;base.height=overlay.height=h;
   const p={view:'uv',camera:fit(c,'uv',w,h),slice:{enabled:false,center:0,width:40},color:'depth',selected:[],baseRenders:0};panels[role]=p;
   function overlayDraw(){ink.clearRect(0,0,w,h);ink.font='bold 15px sans-serif';for(const s of p.selected){const q=project(c.uvn_mm[s.index],p.view,p.camera,w,h);ink.strokeStyle='#161c28';ink.lineWidth=4;ink.beginPath();ink.arc(q[0],q[1],8,0,Math.PI*2);ink.stroke();ink.strokeStyle='#ffe25b';ink.lineWidth=2;ink.stroke();ink.fillStyle='#171c27';ink.fillText(s.id,q[0]+12,q[1]-8);}}
   function draw(){p.baseRenders++;ctx.fillStyle='#f7f8fc';ctx.fillRect(0,0,w,h);const raster=ctx.createImageData(w,h),z=new Float64Array(w*h);z.fill(-Infinity);let visible=0;for(let i=0;i<c.uvn_mm.length;i++){const q=project(c.uvn_mm[i],p.view,p.camera,w,h);if(!inSlice(q[2],p.slice))continue;visible++;const x=Math.round(q[0]),y=Math.round(q[1]);if(x<0||x>=w||y<0||y>=h)continue;const at=y*w+x;if(q[2]<z[at])continue;z[at]=q[2];const rgb=color(c,i,p.color);for(let k=0;k<3;k++)raster.data[at*4+k]=rgb[k];raster.data[at*4+3]=255;}
    // Sparse coarse points need a visible footprint; preserve empty regions.
    ctx.putImageData(raster,0,0);if(role==='coarse'){for(let i=0;i<c.uvn_mm.length;i++){const q=project(c.uvn_mm[i],p.view,p.camera,w,h);if(!inSlice(q[2],p.slice))continue;ctx.fillStyle='rgb('+color(c,i,p.color).join(',')+')';ctx.fillRect(q[0]-1,q[1]-1,2,2);}}
    const names=['u','v','n'],a=axes(p.view);$('status').textContent=`横 ${names[a[0]]} / 纵 ${names[a[1]]}；深度轴 ${names[a[2]]}；切片内 ${visible} 点；${(100/p.camera.scale).toFixed(1)} mm / 100 px。二维重叠不代表同一表面。`;overlayDraw();}
   let pending=null;function requestDraw(){if(pending!==null)return;pending=requestAnimationFrame(()=>{pending=null;draw();});}
   function reset(){p.camera=fit(c,p.view,w,h);const b=bounds(c,p.view);$('center').min=b.lo[2];$('center').max=b.hi[2];$('center').value=p.slice.center=(b.lo[2]+b.hi[2])/2;draw();}
   function sliceChange(){p.slice={enabled:$('slice').checked,center:Number($('center').value),width:Number($('width').value)};$('slice-label').textContent=`中心 ${p.slice.center.toFixed(1)} mm / 厚 ${p.slice.width} mm`;requestDraw();}
   $('view').onchange=()=>{p.view=$('view').value;reset();sliceChange();};$('fit').onclick=reset;$('slice').onchange=sliceChange;$('center').oninput=sliceChange;$('width').oninput=sliceChange;$('color').onchange=()=>{p.color=$('color').value;draw();};
   for(const [id,factor]of [['plus',1.5],['minus',1/1.5]])$(id).onclick=()=>{p.camera.scale=Math.max(.02,Math.min(300,p.camera.scale*factor));draw();};
   const pos=e=>{const b=overlay.getBoundingClientRect();return[(e.clientX-b.left)*w/b.width,(e.clientY-b.top)*h/b.height];};let drag=null;
   overlay.onpointerdown=e=>{const q=pos(e);drag={x:q[0],y:q[1],cx:p.camera.cx,cy:p.camera.cy,moved:false};overlay.setPointerCapture(e.pointerId);};
   overlay.onpointermove=e=>{if(!drag)return;const q=pos(e),dx=q[0]-drag.x,dy=q[1]-drag.y;if(Math.hypot(dx,dy)>4)drag.moved=true;if(drag.moved){p.camera.cx=drag.cx-dx/p.camera.scale;p.camera.cy=drag.cy+dy/p.camera.scale;requestDraw();}};
   overlay.onpointercancel=()=>{drag=null;};overlay.onpointerup=e=>{if(!drag)return;const moved=drag.moved;drag=null;if(moved)return;const q=pos(e),hit=pick(c,p.view,p.camera,w,h,q[0],q[1],p.slice);if(!hit){$('hit').textContent='附近没有当前切片内的实测点，请放大后再选。';return;}$('hit').textContent=`原始行 ${c.original_rows[hit.index]}；点击邻域 ${hit.candidates} 点，深度跨度 ${hit.depth_span_mm.toFixed(2)} mm。必要时打开切片或换侧面排除遮挡。`;onPick(role,hit.index,{...hit,view:p.view,slice:{...p.slice},camera:{...p.camera}});};
   overlay.onwheel=e=>{e.preventDefault();const q=pos(e),wx=p.camera.cx+(q[0]-w/2)/p.camera.scale,wy=p.camera.cy-(q[1]-h/2)/p.camera.scale;p.camera.scale=Math.max(.02,Math.min(300,p.camera.scale*(e.deltaY<0?1.18:1/1.18)));p.camera.cx=wx-(q[0]-w/2)/p.camera.scale;p.camera.cy=wy+(q[1]-h/2)/p.camera.scale;requestDraw();};
   p.markers=selected=>{p.selected=selected;overlayDraw();};reset();sliceChange();
  }return{markers(s){for(const role of ['coarse','fine'])panels[role].markers(s.pairs.filter(x=>x[role]!==null).map(x=>({id:x.id,index:x[role]})));},panels};
 }
 const api={axes,bounds,fit,project,inSlice,pick,attach};if(typeof module!=='undefined'&&module.exports)module.exports=api;else root.ManualPicker2D=api;
})(globalThis);
