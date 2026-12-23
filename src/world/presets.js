// One-click setups: only start positions and driver commands. The crashes themselves are always simulated.
export const D=(speed,time)=>({type:'drive',speed,time});
export const PRE={
 'Wall at 60 mph':()=>[{id:'sedan',x:4,z:0,yaw:0,actions:[D(60,4)]}],
 'Head-on, 60 + 60 mph':()=>[{id:'sedan',x:-34,z:0,yaw:0,actions:[D(60,4)]},{id:'pickup',x:28,z:.35,yaw:Math.PI,actions:[D(60,4)]}],
 'Offset barrier, 40 mph':()=>[{id:'sedan',x:10,z:13.5,yaw:0,actions:[D(40,4)]}],
 'T-bone at the crossing':()=>[{id:'sedan',x:-18,z:0,yaw:0,actions:[D(30,3)]},{id:'pickup',x:.6,z:32.5,yaw:Math.PI/2,actions:[D(55,3)]}],
 'Airbags on against off':()=>[{id:'hatch',x:12,z:-1.4,yaw:0,bag:true,actions:[D(45,4)]},{id:'hatch',x:12,z:1.4,yaw:0,bag:false,actions:[D(45,4)]}],
 'Sports car, 120 mph':()=>[{id:'sport',x:-10,z:0,yaw:0,actions:[D(120,4)]}],
 'SUV against hatchback':()=>[{id:'suv',x:-20,z:0,yaw:0,actions:[D(45,4)]},{id:'hatch',x:22,z:.5,yaw:Math.PI,actions:[D(45,4)]}],
 'Pole, 45 mph':()=>[{id:'sedan',x:12,z:24.1,yaw:0,actions:[D(45,4)]}],
 'Mega ramp jump':()=>[{id:'pickup',x:-52,z:42,yaw:0,actions:[D(65,4)]}],
 'Pickup up the stairs':()=>[{id:'pickup',x:2,z:-28,yaw:0,actions:[D(38,4)]}],
 'Low bridge':()=>[{id:'pickup',x:8,z:36,yaw:0,actions:[D(50,4)]}],
 'Rollover':()=>[{id:'sedan',x:-26,z:16.75,yaw:0,actions:[D(58,4)]}],
 'Motorway pile-up':()=>[{id:'sedan',x:36,z:0,yaw:.5,roll:false,actions:[]},{id:'suv',x:4,z:.5,yaw:0,actions:[D(50,3)]},{id:'hatch',x:-16,z:-.5,yaw:0,actions:[D(65,3)]}],
 'Mesh against beams':()=>[{id:'sedan',mode:'mesh',x:-32,z:0,yaw:0,actions:[D(50,4)]},{id:'sedan',mode:'beam',x:28,z:.1,yaw:Math.PI,actions:[D(50,4)]}]};
