// Henan V3 asset demo: base roads + dynamic chunk loading with 4-level LOD.
// Three.js 0.160.0 vendored, no CDN. Meters, Y-up, +X east, +Z south.
// Needs a local HTTP server (file:// blocks ES modules + GLB fetch).
import * as THREE from 'three';
import { GLTFLoader } from '../vendor/GLTFLoader.js';
import { PhysicsWorld } from '../../physics/src/physics-world.js';
import { CarPhysics, PresetCars } from '../../physics/src/car-physics.js';
import { CollisionSystem, Layers } from '../../physics/src/collision-system.js';
import { buildV3ChunkCollision } from '../../physics/src/v3-collision-adapter.js'; // V0.1.1：V3 碰撞数据适配（绕序/护栏/建筑）
import { decideChunks, diffChunks, DEFAULT_LOD_DISTANCES } from './chunk_logic.js';

import { refineFacade, roofDetails, streetFronts } from './city_detail.js';
import {BasicWalk,person} from './basic_walk.js';
import {upgradeTrees} from './vegetation.js';
import {installH2R} from './h2r_vehicle.js';
import {alignSupports} from './overpass.js';

const app = document.getElementById('app');
const hud = document.getElementById('hud');
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.setSize(innerWidth, innerHeight);
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
app.appendChild(renderer.domElement);

const scene = new THREE.Scene();
scene.background = new THREE.Color(0xb9cddc); // neutral daylight
scene.fog = new THREE.Fog(0xd0d9de, 660, 2000);
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.03;
// Procedural daylight environment (no external HDR): equirect gradient canvas
// -> PMREM, so PBR glass/metal have something to reflect.
{
  const cv = document.createElement('canvas'); cv.width = 512; cv.height = 256;
  const g = cv.getContext('2d');
  const grad = g.createLinearGradient(0, 0, 0, 256);
  grad.addColorStop(0, '#7299c1'); grad.addColorStop(0.37, '#a8bed2'); grad.addColorStop(.49,'#dfe5e5');
  grad.addColorStop(0.60, '#a1aaa5'); grad.addColorStop(1, '#747a6e');
  g.fillStyle = grad; g.fillRect(0, 0, 512, 256);
  const sunG = g.createRadialGradient(120, 80, 2, 120, 80, 42);
  sunG.addColorStop(0, 'rgba(255,248,225,.85)'); sunG.addColorStop(1, 'rgba(255,240,210,0)');
  g.fillStyle = sunG; g.fillRect(0, 0, 512, 256);
  const envTex = new THREE.CanvasTexture(cv);
  envTex.mapping = THREE.EquirectangularReflectionMapping;
  envTex.colorSpace = THREE.SRGBColorSpace;
  const pmrem = new THREE.PMREMGenerator(renderer);
  scene.environment = pmrem.fromEquirectangular(envTex).texture;
  scene.background=envTex; pmrem.dispose();
}
const maxAniso=Math.min(8,renderer.capabilities.getMaxAnisotropy());
const markingFadeUniforms={uFadeStart:{value:65},uFadeEnd:{value:160}};
function configureTexture(tex, isColor = false) {
  if (!tex) return;
  tex.anisotropy = maxAniso;
  tex.generateMipmaps = true;
  tex.minFilter = THREE.LinearMipmapLinearFilter;
  tex.magFilter = THREE.LinearFilter;
  if (isColor) tex.colorSpace = THREE.SRGBColorSpace;
  tex.needsUpdate = true;
}

function applyMaterialFixes(group, isBaseRoads = false) {
  group.traverse(o => {
    if (!o.isMesh) return;
    if (/^collision/i.test(o.name) || (o.parent && /^collision/i.test(o.parent.name))) {
      o.visible = false;
      return;
    }
    const mats = [].concat(o.material);
    for (const m of mats) {
      const name = (m.name || '').toLowerCase();
      // 1) Apply envMapIntensity from glTF extras when present
      const v = m.userData && m.userData.envMapIntensity;
      if (typeof v === 'number') m.envMapIntensity = v;

      // 2) Full mipmap + anisotropy on all PBR texture channels
      configureTexture(m.map, true);
      configureTexture(m.normalMap, false);
      configureTexture(m.roughnessMap, false);
      configureTexture(m.metalnessMap, false);
      configureTexture(m.aoMap, false);
      configureTexture(m.emissiveMap, true);

      // 3) Fix road/grass/ground z-fighting & backface culling visibility
      if (/^asphalt/.test(name)) {
        m.side = THREE.DoubleSide;
        m.polygonOffset = true;
        m.polygonOffsetFactor = -2;
        m.polygonOffsetUnits = -2;
        m.envMapIntensity = 0.12;
        m.roughness = Math.max(m.roughness, 0.9);
        m.normalScale?.multiplyScalar(0.35);
      } else if (/^sidewalk|^tactile|^curb/.test(name)) {
        m.side = THREE.DoubleSide;
        m.polygonOffset = true;
        m.polygonOffsetFactor = -1;
        m.polygonOffsetUnits = -1;
      } else if (/^grass|^ground/.test(name)) {
        m.polygonOffset = true;
        m.polygonOffsetFactor = 2;
        m.polygonOffsetUnits = 2;
        m.metalness = 0.0;
        m.roughness = Math.max(m.roughness ?? 0.92, 0.88);
      } else if (/^marking/.test(name)) {
        m.side = THREE.DoubleSide;
        m.transparent = true;
        m.depthWrite = false;
        m.polygonOffset = true;
        m.polygonOffsetFactor = -4;
        m.polygonOffsetUnits = -4;
        if (!m.userData._markingFadePatched) {
          m.userData._markingFadePatched = true;
          m.onBeforeCompile = (shader) => {
            shader.uniforms.uFadeStart = markingFadeUniforms.uFadeStart;
            shader.uniforms.uFadeEnd = markingFadeUniforms.uFadeEnd;
            shader.vertexShader = shader.vertexShader
              .replace('#include <common>', '#include <common>\nvarying float vMarkDist;')
              .replace('#include <project_vertex>', '#include <project_vertex>\nvMarkDist = -mvPosition.z;');
            shader.fragmentShader = shader.fragmentShader
              .replace('#include <common>', '#include <common>\nuniform float uFadeStart;\nuniform float uFadeEnd;\nvarying float vMarkDist;')
              .replace(
                '#include <dithering_fragment>',
                'float mf = 1.0 - smoothstep(uFadeStart, uFadeEnd, vMarkDist);\ngl_FragColor.a *= mf;\nif (gl_FragColor.a < 0.03) discard;\n#include <dithering_fragment>'
              );
          };
          m.needsUpdate = true;
        }
      } else if (/glass|curtain|noise_barrier/.test(name)) {
        m.envMapIntensity = Math.max(m.envMapIntensity ?? 1.2, 1.2);
        m.roughness = Math.min(m.roughness ?? 0.14, 0.18);
      }

      // 4) Guard against broken ORM metallic=1.0 without metalnessMap
      if (/asphalt|sidewalk|tactile|concrete/.test(name) && !m.metalnessMap) {
        m.metalness = 0.05;
      }

      refineFacade(m);

      // Render ordering safety net for base roads layer
      if (isBaseRoads) {
        if (/^ground/.test(name)) o.renderOrder = 0;
        else if (/^grass/.test(name)) o.renderOrder = 1;
        else if (/^asphalt/.test(name)) o.renderOrder = 2;
        else if (/^sidewalk|^tactile|^curb/.test(name)) o.renderOrder = 3;
        else if (/^marking/.test(name)) o.renderOrder = 4;
      }
    }
  });
}

const camera = new THREE.PerspectiveCamera(55, innerWidth / innerHeight, 0.5, 2600);
camera.position.set(-260, 150, 300);
const sun = new THREE.DirectionalLight(0xfff0d7, 2.1);
sun.position.set(-600, 380, -300);
sun.castShadow = true;
sun.shadow.camera.far=1650;
sun.shadow.normalBias=.09;
sun.shadow.bias=-.00011;
sun.shadow.mapSize.set(2048, 2048);
sun.shadow.camera.left = -550; sun.shadow.camera.right = 550;
sun.shadow.camera.top = 550; sun.shadow.camera.bottom = -550;
sun.shadow.camera.updateProjectionMatrix();
scene.add(sun, new THREE.HemisphereLight(0xd5e7f2, 0xaaa59a, 1.13));

const loader = new GLTFLoader();
const loaded = new Map();      // chunkId -> {lod, group}
let manifest = null;
let lodOverride = null;        // null = auto by distance
let flyMode = false;
const stats = { loads: 0, unloads: 0, relods: 0 };

function disposeGroup(group) {
  group.traverse(o => {
    if (o.isInstancedMesh) o.dispose();
    if (o.geometry) o.geometry.dispose();
    if (o.material) {
      for (const m of [].concat(o.material)) {
        for (const v of Object.values(m)) if (v?.isTexture) v.dispose();
        m.dispose();
      }
    }
  });
  scene.remove(group);
}

async function loadChunk(entry, lod) {
  const url = '../' + entry.files['lod' + lod].file;
  const gltf = await loader.loadAsync(url);
  const group = gltf.scene;
  group.traverse(o => {
    if (o.name === 'collision') o.visible = false;
    if (o.isMesh) { o.castShadow = lod <= 1; o.receiveShadow = true; }
  });
  const prev = loaded.get(entry.chunk);
  if (prev) disposeGroup(prev.group);
  loaded.set(entry.chunk, { lod, group });
  applyMaterialFixes(group);
  roofDetails(group,lod);
  try { upgradeTrees(group,lod); } catch(error) { console.warn("Tree detail skipped",error); }
  try { streetFronts(group,lod); } catch(error) { console.warn('Street details skipped',error); }
  scene.add(group);
}

let updatingChunks = false;
let life=null;
async function updateChunks() {
  if (!manifest || updatingChunks) return;  // avoid duplicate loads while GLBs are in flight
  updatingChunks = true;
  try {
  const cam = life?.walking?life.pos:car.position;
  let next = decideChunks(cam, manifest, {lod0:100,lod1:230,lod2:420,lod3:650},{prevMap:new Map([...loaded].map(([id,v])=>[id,v.lod])),velocity:life?.walking?{x:0,y:0,z:0}:car.velocity});
  if (lodOverride !== null) {
    next = new Map([...next].map(([c, l]) => [c, l === null ? null : lodOverride]));
  }
  const prev = new Map(manifest.chunks.map(e =>
    [e.chunk, loaded.has(e.chunk) ? loaded.get(e.chunk).lod : null]));
  const { load, unload, relod } = diffChunks(prev, next);
  for (const cid of unload) {
    disposeGroup(loaded.get(cid).group); loaded.delete(cid); stats.unloads++;
  }
  const byId = Object.fromEntries(manifest.chunks.map(e => [e.chunk, e]));
  for (const task of [
    ...load.map(({ chunk, lod }) => async () => { stats.loads++; return loadChunk(byId[chunk], lod); }),
    ...relod.map(({ chunk, lod }) => async () => { stats.relods++; return loadChunk(byId[chunk], lod); }),
  ]) { await task(); if(ready)await new Promise(resolve=>requestAnimationFrame(resolve)); }
  } finally { updatingChunks = false; }
}

const collision = new CollisionSystem();
const world = new PhysicsWorld();
const car = new CarPhysics(collision, PresetCars.sedan(), {position:{x:0,y:.75,z:0},yaw:0});
world.addBody(car);
const vehicle = new THREE.Group(); scene.add(vehicle);
let rider=null;
let h2r=null,vehicleMessage='川崎 H2R';
const paint = new THREE.MeshStandardMaterial({color:0x1458a8,metalness:.65,roughness:.23});
const glass = new THREE.MeshStandardMaterial({color:0x14232e,metalness:.45,roughness:.15});
const rubber = new THREE.MeshStandardMaterial({color:0x171717,roughness:.9});
const metal = new THREE.MeshStandardMaterial({color:0xb8c0ca,metalness:.8,roughness:.28});
function mesh(g,m,x,y,z,parent=vehicle){const o=new THREE.Mesh(g,m);o.position.set(x,y,z);parent.add(o);o.castShadow=true;return o;}
function shell(rings,mat){const v=[],idx=[];for(const [z,w,lo,hi] of rings){v.push(-w,lo,z,w,lo,z,w,hi-.12,z,w*.82,hi,z,-w*.82,hi,z,-w,hi-.12,z);}for(let j=0;j<rings.length-1;j++)for(let k=0;k<6;k++){const a=j*6+k,b=j*6+(k+1)%6;idx.push(a,b,a+6,b,b+6,a+6);}for(let k=1;k<5;k++){idx.push(0,k+1,k);const a=(rings.length-1)*6;idx.push(a,a+k,a+k+1);}const g=new THREE.BufferGeometry();g.setAttribute('position',new THREE.Float32BufferAttribute(v,3));g.setIndex(idx);g.computeVertexNormals();mat.side=THREE.DoubleSide;return mesh(g,mat,0,0,0);}
shell([[-2.25,.78,-.38,.02],[-1.9,.91,-.42,.16],[-.7,.94,-.43,.23],[.8,.94,-.43,.20],[1.9,.89,-.37,.04],[2.25,.74,-.30,-.06]],paint);
shell([[-1.22,.73,.14,.22],[-.65,.73,.20,.70],[.45,.72,.20,.72],[1.17,.78,.16,.22]],glass);
shell([[-.67,.70,.67,.72],[.42,.70,.68,.74]],paint);
const wheels=[];for(const x of [-.92,.92])for(const z of [-1.35,1.35]){const pivot=new THREE.Group();pivot.position.set(x,-.40,z);vehicle.add(pivot);const tire=mesh(new THREE.CylinderGeometry(.34,.34,.23,32),rubber,0,0,0,pivot);tire.rotation.z=Math.PI/2;const rim=mesh(new THREE.CylinderGeometry(.23,.23,.24,20),metal,0,0,0,pivot);rim.rotation.z=Math.PI/2;wheels.push(pivot);}
for(const x of [-.62,.62]){mesh(new THREE.BoxGeometry(.48,.12,.08),new THREE.MeshStandardMaterial({color:0xffffff,emissive:0xffffff,emissiveIntensity:.8}),x,-.08,2.21);mesh(new THREE.BoxGeometry(.48,.12,.08),new THREE.MeshStandardMaterial({color:0xff1111,emissive:0xff0000}),x,-.06,-2.21);mesh(new THREE.BoxGeometry(.23,.13,.30),paint,x*1.55,.27,.7);}
mesh(new THREE.BoxGeometry(1.12,.16,.07),rubber,0,-.25,2.24);
const keys=new Set();let first=false,ready=false,spawn={x:0,y:.75,z:0},yaw=0;
for(const b of document.querySelectorAll('[data-key]')){const k=b.dataset.key;b.onpointerdown=e=>{e.preventDefault();b.setPointerCapture(e.pointerId);keys.add(k);};b.onpointerup=b.onpointercancel=b.onlostpointercapture=()=>keys.delete(k);}
const mapping={ArrowUp:'gas',w:'gas',ArrowDown:'brake',s:'brake',ArrowLeft:'left',a:'left',ArrowRight:'right',d:'right',r:'reverse'};
addEventListener('keydown',e=>{if(mapping[e.key]){e.preventDefault();keys.add(mapping[e.key]);}});addEventListener('keyup',e=>keys.delete(mapping[e.key]));addEventListener('blur',()=>keys.clear());document.addEventListener('visibilitychange',()=>keys.clear());
document.getElementById('view').onclick=()=>{first=!first;vehicle.visible=!!h2r||!first;};document.getElementById('reset').onclick=()=>car.reset(spawn,yaw);document.getElementById('quality').onclick=()=>{renderer.setPixelRatio(renderer.getPixelRatio()>1?1:Math.min(devicePixelRatio,1.8));renderer.setSize(innerWidth,innerHeight);};
async function init(){try{h2r=await installH2R(loader,vehicle);
const riderMount=new THREE.Group(); riderMount.rotation.y=Math.PI/2; h2r.mount.add(riderMount);
rider=person(0x26343b); rider.position.set(0,-.055,-.34); rider.userData.ridePose(); riderMount.add(rider);}catch(e){vehicleMessage='H2R加载失败 · 临时车';console.warn(e);}manifest=await(await fetch('../ASSET_MANIFEST.json')).json();const base=await loader.loadAsync('../models/henan_v3_base_roads.glb');base.scene.traverse(o=>{if(o.name==='collision')o.visible=false;if(o.isMesh)o.receiveShadow=true;});applyMaterialFixes(base.scene,true);scene.add(base.scene);
collision.registerChunk({id:'ground',ground:[{x:0,y:0,z:0,halfX:600,halfZ:500}]});
const cm=await(await fetch('../models/collision/collision_manifest.json')).json();
alignSupports(base.scene,cm.objects);
// V0.1.1 碰撞接入（物理侧，不改渲染）：
//  - 旧代码只收 n.y>0.35 的 deck/ramp 三角面，但 V3 碰撞 GLB 的 216 个面全部绕序朝下 → 全被丢弃 → 高架/匝道无碰撞。
//    现交由 v3-collision-adapter 统一修正绕序并生成 ground 三角面。
//  - 护栏（零厚度墙带）经 v3-collision-adapter 转为 OBB 墙段；建筑/桥墩/障碍物用 collision_manifest.json 的真实 bbox_m。
//    （旧代码用 placement.json 的 width_m/depth_m —— 该字段不存在 → 全部 8×8 假盒；护栏/桥墩/障碍从未注册。）
for(const [id,entry] of Object.entries(cm.files)){const gl=await loader.loadAsync('../'+entry.file);gl.scene.updateMatrixWorld(true);
  const tri={deck:[],ramp:[],guardrail:[]};
  gl.scene.traverse(o=>{if(!o.isMesh)return;const pos=o.geometry.attributes.position,ind=o.geometry.index;const name=o.name+' '+o.parent.name;
    const kind=(/deck|collision_road/i.test(name))?'deck':(/ramp/i.test(name)?'ramp':(/guardrail/i.test(name)?'guardrail':null));if(!kind)return;
    const v=i=>new THREE.Vector3().fromBufferAttribute(pos,ind?ind.getX(i):i).applyMatrix4(o.matrixWorld);const out=tri[kind];
    for(let i=0;i<(ind?ind.count:pos.count);i+=3){const a=v(i),b=v(i+1),c=v(i+2);out.push({a:a.toArray(),b:b.toArray(),c:c.toArray()});}});
  const built=buildV3ChunkCollision({deck:tri.deck,ramp:tri.ramp,guardrail:tri.guardrail,objects:cm.objects,chunkId:id});
  collision.registerChunk({id,ground:built.ground,boxes:built.boxes});
  disposeGroup(gl.scene);}
await updateChunks();ready=true;hud.textContent='驾驶已就绪';}
init().catch(e=>{hud.textContent='加载失败：'+e.message;console.error(e);});
// V0.1.2: render interpolated physics snapshots; camera uses one coherent pose.
const previousRotation = new THREE.Quaternion();
const currentRotation = new THREE.Quaternion();
const heading = new THREE.Quaternion();
const up = new THREE.Vector3(0,1,0);
const anchor = new THREE.Vector3();
const offset = new THREE.Vector3();
const target = new THREE.Vector3();
let cameraReady=false, lastView=first, cameraY=0, cameraYaw=0;
let last=performance.now(),check=0;
const resetCar=()=>{car.reset(spawn,yaw);cameraReady=false;};
life=new BasicWalk({scene,renderer,camera,collision,car,vehicle,keys,ready:()=>ready,resetCar});
document.getElementById('reset').onclick=()=>life.reset();
document.getElementById('view').onclick=()=>{if(life.toggleView())return;first=!first;cameraReady=false;vehicle.visible=!!h2r||!first;};
function animate(t){
  requestAnimationFrame(animate);
  const dt=Math.max(0,Math.min(.05,(t-last)/1000));last=t;
  if(ready){
    if(life.walking)car.setInput({steer:0,throttle:0,brake:1,handbrake:1,reverse:false});
    else car.setInput({handbrake:0,steer:(keys.has('left')?1:0)-(keys.has('right')?1:0),throttle:keys.has('gas')||keys.has('reverse')?1:0,brake:keys.has('brake')?1:0,reverse:keys.has('reverse')});
    world.step(dt);
    if(Math.abs(car.position.x)>475||Math.abs(car.position.z)>475||car.position.y< -5)resetCar();
    world.interpolatePosition(car,vehicle.position);
    previousRotation.set(car.prevQuat.x,car.prevQuat.y,car.prevQuat.z,car.prevQuat.w);
    currentRotation.set(car.quat.x,car.quat.y,car.quat.z,car.quat.w);
    vehicle.quaternion.copy(previousRotation).slerp(currentRotation,world.alpha);
    if(h2r){const local=car.quat.rotateInv(car.velocity);h2r.update(dt,local.z,car.steerAngle);vehicle.visible=true;}
    if(!life.walking){
    const q=vehicle.quaternion;
    const yawNow=Math.atan2(2*(q.w*q.y+q.x*q.z),1-2*(q.y*q.y+q.x*q.x));
    if(!cameraReady||lastView!==first){cameraY=vehicle.position.y;cameraYaw=yawNow;cameraReady=true;lastView=first;}
    else {cameraY+=(vehicle.position.y-cameraY)*(-Math.expm1(-dt*12));const delta=Math.atan2(Math.sin(yawNow-cameraYaw),Math.cos(yawNow-cameraYaw));cameraYaw+=delta*(-Math.expm1(-dt*18));}
    heading.setFromAxisAngle(up,cameraYaw);
    anchor.copy(vehicle.position);anchor.y=cameraY;
    offset.set(0,first?.6:(h2r?2.45:3.2),first?(h2r?-.10:.35):(h2r?-5.25:-7)).applyQuaternion(heading).add(anchor);
    target.set(0,first?.52:.65,first?25:3).applyQuaternion(heading).add(anchor);
    camera.position.copy(offset);camera.lookAt(target);
    }else cameraReady=false;
    vehicle.visible=life.walking||!!h2r||!first;
    life.update(dt);
    if(rider)rider.visible=!life.walking&&!first;
    if(t-check>250){check=t;updateChunks().catch(console.error);hud.textContent=`${life.walking?"步行":Math.round(car.speedKmh)+" km/h"} · 区块 ${loaded.size}/16 · V0.2.0 北三环 · ${vehicleMessage}`;}
  }
  renderer.render(scene,camera);
}
requestAnimationFrame(animate);
addEventListener('resize',()=>{camera.aspect=innerWidth/innerHeight;camera.updateProjectionMatrix();renderer.setSize(innerWidth,innerHeight);});
