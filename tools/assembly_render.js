/* Offline orthographic triangle rasterizer. Resolve opaque depth first, then
 * composite a single nearest shell surface. UI hit tests use the original mesh. */
function makeRaster(canvas,parts){
  'use strict';
  const ctx=canvas.getContext('2d',{alpha:true});
  const screen=parts.map(p=>new Float32Array(p.pos.length));
  let sw=0,sh=0,image,pixels,zbuf,which,glass,gloss;
  const clamp=v=>v<0?0:v>255?255:v;
  function resize(w,h){
    if(sw===w&&sh===h)return;
    sw=canvas.width=w;sh=canvas.height=h;
    image=ctx.createImageData(sw,sh);pixels=new Uint32Array(image.data.buffer);
    zbuf=new Float32Array(w*h);which=new Int16Array(w*h);
    glass=new Float32Array(w*h);gloss=new Uint8Array(w*h);
  }
  function mesh(p,cam,ratio,translucent,selected){
    const arr=screen[p.id],input=p.pos,indices=p.indices,xv=cam.right,yv=cam.up,zv=cam.out;
    const s=cam.scale*ratio,dx=cam.center[0],dy=cam.center[1],dz=cam.center[2];
    for(let i=0;i<arr.length;i+=3){
      const x=input[i]-dx,y=input[i+1]-dy,z=input[i+2]-dz;
      arr[i]=sw*.5+(x*xv[0]+y*xv[1]+z*xv[2])*s;
      arr[i+1]=sh*.5-(x*yv[0]+y*yv[1]+z*yv[2])*s;
      arr[i+2]=(x*zv[0]+y*zv[1]+z*zv[2])*s;
    }
    const id=p.id,active=id===selected,col=active?[1,.59,.15]:p.color;
    const depth=translucent?glass:zbuf;
    for(let i=0;i<indices.length;i+=3){
      const a=3*indices[i],b=3*indices[i+1],c=3*indices[i+2];
      const ax=arr[a],ay=arr[a+1],az=arr[a+2],bx=arr[b],by=arr[b+1],bz=arr[b+2];
      const cx=arr[c],cy=arr[c+1],cz=arr[c+2];
      const x0=Math.max(0,Math.ceil(Math.min(ax,bx,cx)-.5)),x1=Math.min(sw-1,Math.floor(Math.max(ax,bx,cx)-.5));
      const y0=Math.max(0,Math.ceil(Math.min(ay,by,cy)-.5)),y1=Math.min(sh-1,Math.floor(Math.max(ay,by,cy)-.5));
      if(x0>x1||y0>y1)continue;
      const ux=bx-ax,uy=by-ay,uz=bz-az,vx=cx-ax,vy=cy-ay,vz=cz-az;
      const det=ux*vy-uy*vx;
      if(Math.abs(det)<.00001)continue;
      const nx=uy*vz-uz*vy,ny=uz*vx-ux*vz,inv=(det<0?-1:1)/Math.sqrt(nx*nx+ny*ny+det*det);
      const nz=det*inv;
      const sun=Math.max(0,(-.37*nx-.69*ny+.62*det)*inv);
      const rim=1-nz,lum=.52+.51*sun+.09*nz;
      const spec=29*Math.pow(Math.max(0,(-.19*nx-.36*ny+.913*det)*inv),18)+rim*13;
      const tint=clamp(col[0]*255*lum+spec) | (clamp(col[1]*255*lum+spec+3)<<8) |
        (clamp(col[2]*255*lum+spec+5)<<16) | 0xff000000;
      const shine=Math.min(248,24+rim*rim*166+sun*20+spec*1.4);
      const du=vy/det,dv=-uy/det,eu=-vx/det,ev=ux/det;
      const baseU=(x0+.5-ax)*du+(y0+.5-ay)*eu,baseV=(x0+.5-ax)*dv+(y0+.5-ay)*ev;
      for(let y=y0;y<=y1;y++){
        let u=baseU+(y-y0)*eu,v=baseV+(y-y0)*ev,j=y*sw+x0;
        for(let x=x0;x<=x1;x++,j++,u+=du,v+=dv){
          if(u< -1e-7||v< -1e-7||u+v>1.0000001)continue;
          const z=az+u*uz+v*vz;
          if(z<=depth[j])continue;
          depth[j]=z;
          if(translucent){gloss[j]=shine;continue}
          pixels[j]=tint;which[j]=id;
        }
      }
    }
  }
  return (visible,cam,w,h,ratio,selected,quick)=>{
    resize(Math.round(w*ratio),Math.round(h*ratio));
    pixels.fill(0);zbuf.fill(-Infinity);which.fill(-1);glass.fill(-Infinity);
    let transparent=false;
    for(const p of visible){
      const clear=p.g===4&&p.id!==selected;
      transparent=transparent||clear;mesh(p,cam,ratio,clear,selected);
    }
    // Subtle screen-space contact shading. It never changes hit-test positions.
    const near=Math.max(1,Math.round(ratio)),far=near*4;
    for(let y=0;y<sh;++y){
      for(let x=0,j=y*sw;x<sw;++x,++j){
        const id=which[j],z=zbuf[j];
        if(id>=0&&x>=far&&y>=far&&x<sw-far&&y<sh-far){
          const left=which[j-near],right=which[j+near],top=which[j-near*sw],bottom=which[j+near*sw];
          const edge=left!==id||right!==id||top!==id||bottom!==id;
          let f=edge ? .72 : 1;
          if(!quick){
            const t=z+far*.85;
            f-=.064*((zbuf[j-far]>t)+(zbuf[j+far]>t)+(zbuf[j-far*sw]>t)+(zbuf[j+far*sw]>t));
          }
          if(edge&&id===selected)pixels[j]=0xffa4eeff;
          else if(f<1){
            const c=pixels[j];
            pixels[j]=(((c&255)*f)|(((c>>8&255)*f)<<8)|(((c>>16&255)*f)<<16)|0xff000000);
          }
        }
        if(transparent&&glass[j]>z){
          const a=gloss[j];
          if(id<0)pixels[j]=(a<<24)|0x00f2de80;
          else{
            const f=Math.min(.4,a/430),c=pixels[j];
            pixels[j]=(((c&255)*(1-f)+128*f)|(((c>>8&255)*(1-f)+222*f)<<8)|
              (((c>>16&255)*(1-f)+242*f)<<16)|0xff000000);
          }
        }
      }
    }
    ctx.putImageData(image,0,0);
  };
}
