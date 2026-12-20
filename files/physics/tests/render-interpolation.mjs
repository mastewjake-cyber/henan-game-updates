import assert from 'node:assert/strict';
import {PhysicsWorld} from '../src/physics-world.js';
import {CarPhysics,PresetCars} from '../src/car-physics.js';
import {CollisionSystem} from '../src/collision-system.js';
import {Vec3} from '../src/math-utils.js';
for(const fps of [60,90,120,144]){
 const world=new PhysicsWorld(); const collision=new CollisionSystem();
 collision.registerChunk({id:'ground',ground:[{x:0,y:0,z:0,halfX:1000,halfZ:1000}]});
 const car=new CarPhysics(collision,PresetCars.sedan(),{position:{x:0,y:.75,z:0}});world.addBody(car);
 assert.notEqual(car.prevQuat,car.quat);
 let rawRepeats=0,renderRepeats=0,lastRaw,lastRender;
 const out=new Vec3();
 for(let i=0;i<fps*5;i++){car.setInput({throttle:1,steer:0});world.step(1/fps);world.interpolatePosition(car,out);assert.ok(Number.isFinite(out.z));if(i>fps*2){if(lastRaw===car.position.z)rawRepeats++;if(lastRender===out.z)renderRepeats++;}lastRaw=car.position.z;lastRender=out.z;}
 assert.equal(renderRepeats,0);car.reset({x:0,y:.75,z:0},0);world.interpolatePosition(car,out);assert.equal(out.z,0);console.log({fps,rawRepeats,renderRepeats});
}
