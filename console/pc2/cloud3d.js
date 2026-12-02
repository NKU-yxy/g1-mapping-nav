// Orthographic map-frame view. Screen-space pan keeps the wheel anchor fixed.
class CloudView {
  constructor(canvas) {
    this.canvas=canvas; this.ctx=canvas.getContext('2d');
    this.map=null;this.frame=null;this.bounds=null;this.mapScale=.01;this.loadError=false;
    this.reset(true);
  }
  async loadMap(entry,query) {
    const checkbox=document.getElementById('background3d');
    this.bounds=entry.bounds||null;this.map=null;this.loadError=false;checkbox.disabled=true;
    try{
      const r=await fetch('/map3d.bin'+query,{cache:'no-store'});
      if(!r.ok)throw Error('点云读取失败');
      const data=await r.arrayBuffer(),meters=entry.preview_format==='f32_xyz_m';
      const points=meters?new Float32Array(data):new Int16Array(data),unit=meters?1:.01;
      if(!points.length||points.length%3)throw Error('点云长度有误');
      this.map=points;this.mapScale=unit;
      if(!this.bounds){
        const lo=[Infinity,Infinity,Infinity],hi=[-Infinity,-Infinity,-Infinity];
        for(let i=0;i<points.length;i+=3)for(let j=0;j<3;j++){
          const v=points[i+j]*unit;lo[j]=Math.min(lo[j],v);hi[j]=Math.max(hi[j],v)
        }
        this.bounds=[lo,hi];
      }
      checkbox.disabled=false;this.reset(true)
    }catch{this.loadError=true;this.map=null}
    this.draw();
  }
  reset(all=false) {
    this.yaw=-.35;this.pitch=.58;this.span=12;this.fitPending=all;
    this.dx=0;this.dy=0;this.all=all;
  }
  fit(w,h) {
    if(!this.bounds||!w||!h)return;
    const [a,b]=this.bounds,dx=b[0]-a[0],dy=b[1]-a[1],dz=b[2]-a[2];
    const c=Math.abs(Math.cos(this.yaw)),s=Math.abs(Math.sin(this.yaw));
    const width=c*dx+s*dy,height=(s*dx+c*dy)*Math.abs(Math.sin(this.pitch))+dz*Math.abs(Math.cos(this.pitch));
    this.span=1.08*Math.max(.25,width,height*w/h);this.fitPending=false
  }
  pan(x,y,event,button) {
    if(button===0&&!event.shiftKey) {
      this.yaw+=x*.006;this.pitch=Math.max(-1.46,Math.min(1.46,this.pitch+y*.006));
    } else {this.dx+=x;this.dy+=y}
    this.draw();
  }
  zoom(x,y,factor) {
    const extent=this.bounds?Math.hypot(...this.bounds[1].map((v,i)=>v-this.bounds[0][i])):100;
    const next=Math.max(.25,Math.min(Math.max(130,extent*12),this.span*factor)), ratio=this.span/next;
    const w=this.canvas.clientWidth,h=this.canvas.clientHeight;
    this.dx=x-w/2-(x-w/2-this.dx)*ratio;
    this.dy=y-h/2-(y-h/2-this.dy)*ratio;
    this.span=next;this.draw();
  }
  setFrame(f) {
    if(!f?.cloud3d){this.frame=null;this.stamp=null;return}
    if(f.cloud_stamp===this.stamp)return;
    const b=Uint8Array.from(atob(f.cloud3d),c=>c.charCodeAt(0));
    this.frame=new Int16Array(b.buffer);this.stamp=f.cloud_stamp;
  }
  draw() {
    const cv=this.canvas,w=cv.clientWidth,h=cv.clientHeight;
    if(!w||!h||cv.hidden)return;
    const ctx=this.ctx,d=devicePixelRatio||1;
    if(cv.width!==Math.round(w*d)||cv.height!==Math.round(h*d)){cv.width=Math.round(w*d);cv.height=Math.round(h*d)}
    ctx.setTransform(d,0,0,d,0,0);ctx.fillStyle='#12252a';ctx.fillRect(0,0,w,h);
    if(this.fitPending)this.fit(w,h);
    const center=this.bounds?this.bounds[0].map((v,i)=>(v+this.bounds[1][i])*.5):[0,0,0];
    const follow=!this.all&&s.pose&&s.loc&&!off;
    const cx=follow?s.pose[0]:center[0],cy=follow?s.pose[1]:center[1],cz=center[2];
    const k=w/this.span,ca=Math.cos(this.yaw),sa=Math.sin(this.yaw),cb=Math.cos(this.pitch),sb=Math.sin(this.pitch);
    const originX=w/2+this.dx,originY=h/2+this.dy;
    const px=(x,y)=>originX+((x-cx)*ca+(y-cy)*sa)*k;
    const py=(x,y,z)=>originY-((-(x-cx)*sa+(y-cy)*ca)*sb+(z-cz)*cb)*k;
    const plane=s.filtered?.valid?s.filtered.floor_coeff:null;
    const floorAt=(x,y)=>plane?.length===3?plane[0]*x+plane[1]*y+plane[2]:(this.bounds?.[0][2]??0);
    const gridZ=floorAt(cx,cy);
    const drawLine=(a,b,color,width=1)=>{
      ctx.strokeStyle=color;ctx.lineWidth=width;ctx.beginPath();ctx.moveTo(px(a[0],a[1]),py(...a));ctx.lineTo(px(b[0],b[1]),py(...b));ctx.stroke()
    };
    const step=Math.max(.1,10**Math.floor(Math.log10(this.span/8))),reach=Math.ceil(this.span/step)*step;
    for(let n=-reach;n<=reach;n+=step){
      const gx=Math.round(cx/step)*step+n,gy=Math.round(cy/step)*step+n;
      drawLine([gx,cy-reach,gridZ],[gx,cy+reach,gridZ],'#233d42');
      drawLine([cx-reach,gy,gridZ],[cx+reach,gy,gridZ],'#233d42');
    }
    const mapUnit=this.mapScale,liveOrigin=s.filtered?.cloud3d_origin||[0,0,0];
    function dots(arr,stride,size,staticMap) {
      const colors=['#73c8b4','#e5c179','#f19562'];let prev=-1;
      if(staticMap)ctx.fillStyle=connected?'#56737a':'#8eafb5';
      for(let i=0;i<arr.length;i+=stride) {
        if(!staticMap&&E('layer').value==='filtered'&&!arr[i+3])continue;
        const x=staticMap?arr[i]*mapUnit:arr[i]*.01+liveOrigin[0],
              y=staticMap?arr[i+1]*mapUnit:arr[i+1]*.01+liveOrigin[1],
              z=staticMap?arr[i+2]*mapUnit:arr[i+2]*.01+liveOrigin[2];
        const u=px(x,y),v=py(x,y,z);
        if(u<0||u>=w||v<0||v>=h)continue;
        if(!staticMap){const height=z-floorAt(x,y),c=height<.12?0:height<1?1:2;if(c!==prev){ctx.fillStyle=colors[c];prev=c}}
        ctx.fillRect(u,v,size,size);
      }
    }
    if(this.map&&E('background3d').checked)dots(this.map,3,1,true);
    const f=s.filtered, age=f?.age+(performance.now()-received)/1000;
    const fresh=!off&&s.loc&&f?.cloud3d&&age>=0&&age<.5;
    this.setFrame(fresh?f:null);
    const valid=fresh&&(E('layer').value==='raw'||f.valid);
    if(valid&&this.frame)dots(this.frame,4,2.5,false);
    if(s.control?.planned||s.control?.active){
      for(let i=1;i<(s.path||[]).length;i++)drawLine([...s.path[i-1],floorAt(...s.path[i-1])+.04],[...s.path[i],floorAt(...s.path[i])+.04],'#58d1bc',2.5);
    }
    if(s.pose&&s.loc&&!off){
      const [x,y,t]=s.pose,z=floorAt(x,y)+.04,base=[x,y,z],end=[x+.55*Math.cos(t),y+.55*Math.sin(t),z];
      drawLine(base,end,'#ffffff',3);
      ctx.fillStyle='#fff';ctx.beginPath();ctx.arc(px(x,y),py(...base),4,0,2*Math.PI);ctx.fill();
      ctx.fillText('G1',px(x,y)+6,py(...base)-7)
    }
    if(typeof originPick==='object'&&originPick&&originPick.x!==null){
      const ox=originPick.x,oy=originPick.y,oz=floorAt(ox,oy)+.05;
      if(originPick.yaw!==null)drawLine([ox,oy,oz],[ox+.65*Math.cos(originPick.yaw),oy+.65*Math.sin(originPick.yaw),oz],'#ffb642',3);
      ctx.fillStyle='#ffb642';ctx.beginPath();ctx.arc(px(ox,oy),py(ox,oy,oz),5,0,2*Math.PI);ctx.fill();
      ctx.fillText('候选位姿',px(ox,oy)+7,py(ox,oy,oz)-7)
    }
    const note=E('mapNote');note.hidden=!!valid;
    if(!valid)note.textContent=off?(connected?'连接中断':'离线地图预览'):E('layer').value==='filtered'?currentLayer().label:'等待新鲜的三维点云';
    E('cloudHint').textContent=this.loadError?'三维底图加载失败':valid?'实时三维点云 · 地图坐标（米）':'实时点云未更新';
  }
}
