// Read-only connectivity check for the marked lanes, in unrotated map pixels.
import { readFileSync } from 'node:fs';
import assert from 'node:assert/strict';

const read = name => readFileSync(new URL(name, import.meta.url));
const w = 2251, h = 7124, size = w*h, row = 3370;
function pgm(name) {
  const buf = read(name);
  const header = buf.subarray(0, buf.length-size).toString('ascii').replace(/#[^\r\n]*/g,'').trim();
  assert.equal(header.split(/\s+/).join(' '), `P5 ${w} ${h} 255`, name);
  return buf.subarray(buf.length-size);
}
const map = pgm('garage_3w_b.pgm'), mask = pgm('aisles.pgm');
const lanes = JSON.parse(read('geometry.json')).zones.filter(z => z.type==='lane');
const free = new Uint8Array(size);
let marked = 0, valid = 0;
for (let i=0;i<size;i++) {
  if (!mask[i]) continue;
  marked++;
  if (map[i]>205) {free[i]=1; valid++;}
}
const spans = [];
for (let x=0;x<w;x++) {
  if (!mask[row*w+x]) continue;
  const left = x;
  while (x+1<w && mask[row*w+x+1]) x++;
  spans.push([left,x]);
}
console.log({lanes:lanes.length, marked, nonfree:marked-valid, row, spans});
assert.equal(spans.length,2,'Expected two separate connector spans');

// Erode the marked free mask by a 25x25 square (0.6 m in each direction).
// A square is conservative relative to a 0.6 m disk.
const margin = 12;
const horizontal = new Uint8Array(size), safe = new Uint8Array(size);
for (let y=0;y<h;y++){
  let n=0;
  for (let i=y*w;i<(y+1)*w;i++) {
    n=free[i]?n+1:0;
    if (n>2*margin) horizontal[i-margin]=1;
  }
}
const depth = new Int32Array(w);
for (let y=0;y<h;y++)for (let x=0;x<w;x++) {
  const i=y*w+x;
  depth[x]=horizontal[i]?depth[x]+1:0;
  if (depth[x]>2*margin) safe[i-margin*w]=1;
}

const centers = [];
for (const z of lanes) {
  const [a,b,c,d]=z.points;
  const len=([x,y],[u,v])=>Math.hypot(x-u,y-v);
  const midpoint=([x,y],[u,v])=>[(x+u)/2,(y+v)/2];
  const [p,q]=len(a,b)<len(b,c)?[midpoint(a,b),midpoint(c,d)]:[midpoint(b,c),midpoint(d,a)];
  const steps=Math.max(1,Math.ceil(len(p,q)));
  // Exclude the end caps that extend beyond the two centerline endpoints.
  const cap=Math.ceil(.5*len(a,b));
  for (let j=cap;j<=steps-cap;j++) {
    const x=Math.round(p[0]+(q[0]-p[0])*j/steps);
    const y=Math.round(p[1]+(q[1]-p[1])*j/steps);
    assert(safe[y*w+x],`No clearance on centerline at (${x}, ${y})`);
    centers.push(y*w+x);
  }
}
function nearest(x,y) {
  let dist=Infinity, answer;
  for (const i of centers) {
    const d=(i%w-x)**2+(Math.floor(i/w)-y)**2;
    if (d<dist) {dist=d;answer=i;}
  }
  return answer;
}
const start=nearest(1030,1340), goal=nearest(1270,5000);
const xy=i=>[i%w,Math.floor(i/w)];
console.log({start:xy(start),goal:xy(goal),samples:centers.length});
assert(start<row*w && goal>(row+1)*w);
const queue = new Int32Array(valid), seen = new Uint8Array(size);
function flood(space,closed) {
  seen.fill(0);
  for(let k=0;k<2;k++) if (closed&(1<<k)) {
    const [a,b]=spans[k];
    seen.fill(2,row*w+a,row*w+b+1);
  }
  let first=0,last=1;
  queue[0]=start;
  seen[start]=1;
  function add(i) {
    if (space[i] && !seen[i]) {seen[i]=1;queue[last++]=i;}
  }
  while(first<last) {
    const i=queue[first++],x=i%w;
    if(x>0)add(i-1);
    if(x+1<w)add(i+1);
    add(i-w);add(i+w);
  }
  return last;
}
const connected = flood(free,0);
console.log({connected, isolatedFreeLanePixels:valid-connected});
assert.equal(connected,valid,'Disconnected free lane pixels');
for (const closed of [0,1,2,3]) {
  const visited=flood(safe,closed);
  const reached=seen[goal]===1;
  console.log({closed:['none','left','right','both'][closed],visited,reached});
  if (closed===0)assert(centers.every(i=>seen[i]===1),'Disconnected lane centerlines');
  assert.equal(reached,closed!==3);
}
