"use strict";
/* Motor de dithering v2 — opera sobre luma escalar (0..1) e uma paleta 1D
   ordenada por luminância. Ordered (matrizes) e error diffusion (kernels
   seriais) num só lugar. Dead-zone mata o speckle do fundo na origem:
   luma < floor => nível 0, sempre, sem grão. */

/* ---- paletas (hex, pesquisa: Lospec/fornaxvoid) ---- */
const PALETTES = {
  "1-bit floral":  ["#000000","#F7F5EB"],
  "fosforo p1":    ["#000000","#0a2a0a","#1a8a1a","#33FF33"],
  "fosforo p3":    ["#000000","#3a2600","#b37400","#FFB000"],
  "game boy dmg":  ["#0F380F","#306230","#8BAC0F","#9BBC0F"],
  "game boy pocket":["#181818","#4f4f4f","#8f8f8f","#c4c4c4"],
  "cga 4":         ["#000000","#55FFFF","#FF55FF","#FFFFFF"],
  "c64":           ["#000000","#352879","#6c5eb5","#70a4b2","#588d43",
                    "#b8c76f","#a1683c","#ffffff"],
  "feiticaria":    ["#000000","#666361","#A8E05E","#B7AED9","#F7F5EB"],
  "termico":       ["#05041a","#12408f","#0f9acc","#f2d926","#ff4108","#ffffff"],
};

/* ---- algoritmos ---- */
const ORDERED = {  // matrizes normalizadas 0..1
  "bayer 2x2": mtx([[0,2],[3,1]]),
  "bayer 4x4": mtx([[0,8,2,10],[12,4,14,6],[3,11,1,9],[15,7,13,5]]),
  "bayer 8x8": bayer8(),
  "halftone dot": halftone(),
  "linhas 45": lines45(),
};
const DIFFUSION = {  // kernels: [dx,dy,peso], soma normalizada pelo divisor
  "floyd-steinberg": {div:16, k:[[1,0,7],[-1,1,3],[0,1,5],[1,1,1]]},
  "atkinson":        {div:8,  k:[[1,0,1],[2,0,1],[-1,1,1],[0,1,1],[1,1,1],[0,2,1]]},
  "jarvis":          {div:48, k:[[1,0,7],[2,0,5],[-2,1,3],[-1,1,5],[0,1,7],
                                 [1,1,5],[2,1,3],[-2,2,1],[-1,2,3],[0,2,5],
                                 [1,2,3],[2,2,1]]},
  "stucki":          {div:42, k:[[1,0,8],[2,0,4],[-2,1,2],[-1,1,4],[0,1,8],
                                 [1,1,4],[2,1,2],[-2,2,1],[-1,2,2],[0,2,4],
                                 [1,2,2],[2,2,1]]},
  "sierra lite":     {div:4,  k:[[1,0,2],[-1,1,1],[0,1,1]]},
};
const RAMPS = {
  ".:-=+*#%@": " .:-=+*#%@",
  "blocos":    " ░▒▓█",
  "denso":     " .,:;i1tfLCG08@",
};

function hex2rgb(h){return [parseInt(h.slice(1,3),16),
                            parseInt(h.slice(3,5),16),parseInt(h.slice(5,7),16)];}
function lum(rgb){return 0.2126*rgb[0]+0.7152*rgb[1]+0.0722*rgb[2];}
function paletteRGB(name){
  return (PALETTES[name]||PALETTES["1-bit floral"]).map(hex2rgb)
         .sort((a,b)=>lum(a)-lum(b));
}
function mtx(m){const n=m.length,d=n*n,o=[];
  for(const row of m)o.push(row.map(v=>(v+0.5)/d));return {n,m:o};}
function bayer8(){let b=[[0,2],[3,1]];
  for(let s=0;s<2;s++){const n=b.length,r=[];
    for(let y=0;y<2*n;y++){r.push([]);for(let x=0;x<2*n;x++){
      const q=(y<n?0:2)+(x<n?0:(y<n?1:3));  // 0,1,2,3 quadrantes
      const base=[[0,2],[3,1]][y<n?0:1][x<n?0:1];
      r[y].push(4*b[y%n][x%n]+base);}}b=r;}
  const d=b.length*b.length;return {n:b.length,m:b.map(r=>r.map(v=>(v+0.5)/d))};}
function halftone(){const n=8,c=(n-1)/2,vals=[];let flat=[];
  for(let y=0;y<n;y++){vals.push([]);for(let x=0;x<n;x++){
    const d=Math.hypot(x-c,y-c);vals[y].push(d);flat.push(d);}}
  flat.sort((a,b)=>a-b);const rank=v=>flat.indexOf(v);
  return {n,m:vals.map(r=>r.map(v=>(rank(v)+0.5)/(n*n)))};}
function lines45(){const n=8,m=[];
  for(let y=0;y<n;y++){m.push([]);for(let x=0;x<n;x++)
    m[y].push((((x+y)%n)+0.5)/n);}return {n,m};}

/* aplica dither. src: Float32 luma[w*h]; escreve rgba em outData (Uint8Clamped).
   opts: {algo, palette, floor, gamma, serpentine} */
function dither(src, w, h, outData, opts){
  const pal = opts._pal || (opts._pal = paletteRGB(opts.palette));
  const nlev = pal.length, floor = opts.floor, g = opts.gamma||1;
  const ord = ORDERED[opts.algo], dif = DIFFUSION[opts.algo];
  const put=(i,rgb)=>{const j=i*4;outData[j]=rgb[0];outData[j+1]=rgb[1];
                      outData[j+2]=rgb[2];outData[j+3]=255;};
  if(dif){
    const buf=Float32Array.from(src);
    for(let y=0;y<h;y++){
      const ltr=!opts.serpentine||y%2===0;
      for(let k=0;k<w;k++){
        const x=ltr?k:w-1-k, i=y*w+x;
        let L=buf[i];
        if(L<floor){put(i,pal[0]);continue;}
        L=Math.pow(Math.min(1,Math.max(0,L)),g);
        const lev=Math.round(L*(nlev-1));
        const err=L-lev/(nlev-1);
        put(i,pal[lev]);
        for(const[dx0,dy,wt]of dif.k){
          const dx=ltr?dx0:-dx0, nx=x+dx, ny=y+dy;
          if(nx>=0&&nx<w&&ny<h)buf[ny*w+nx]+=err*wt/dif.div;
        }
      }
    }
  }else{
    const M=ord||ORDERED["bayer 4x4"];
    for(let y=0;y<h;y++)for(let x=0;x<w;x++){
      const i=y*w+x;let L=src[i];
      if(L<floor){put(i,pal[0]);continue;}
      L=Math.pow(Math.min(1,Math.max(0,L)),g);
      const t=M.m[y%M.n][x%M.n]-0.5;
      const lev=Math.min(nlev-1,Math.max(0,
                 Math.round(L*(nlev-1)+t)));
      put(i,pal[lev]);
    }
  }
}

/* modo ASCII: desenha glifos no ctx (full res). src luma reduzido w*h. */
function asciiDraw(src, w, h, ctx, cw, ch, opts){
  const pal = paletteRGB(opts.palette);
  const ramp = RAMPS[opts.ramp] || RAMPS[".:-=+*#%@"];
  const floor = opts.floor, g = opts.gamma||1;
  // glifo na cor brilhante da paleta: a DENSIDADE do caractere já dá a
  // intensidade; escalar a cor por luma deixava tudo escuro/invisível.
  const bright = `rgb(${pal[pal.length-1].join(",")})`;
  const mid = `rgb(${pal[Math.max(1,pal.length-2)].join(",")})`;
  ctx.fillStyle = `rgb(${pal[0].join(",")})`;
  ctx.fillRect(0,0,w*cw,h*ch);
  ctx.font = `${ch}px "JetBrains Mono","IBM Plex Mono",monospace`;
  ctx.textBaseline = "top";
  for(let y=0;y<h;y++)for(let x=0;x<w;x++){
    let L=src[y*w+x];
    if(L<floor)continue;
    L=Math.pow(Math.min(1,Math.max(0,L)),g);
    const gi=Math.min(ramp.length-1,Math.floor(L*(ramp.length-1)+0.5));
    const ch_=ramp[gi];
    if(ch_===" ")continue;
    ctx.fillStyle = L>0.5 ? bright : mid;
    ctx.fillText(ch_,x*cw,y*ch);
  }
}

const API = {PALETTES, ORDERED, DIFFUSION, RAMPS, dither, asciiDraw,
             paletteRGB};
if (typeof window !== "undefined") window.DITHER = API;
if (typeof module !== "undefined") module.exports = API;
