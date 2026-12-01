import {generateSpline, SplinePose} from '../release/smooth-bspline-planner/src/planner';
const start: SplinePose = {x:0,y:0,yaw:0};
const goal: SplinePose = {x:2,y:0.005,yaw:0};
async function check(){
 const result=await generateSpline(start,goal);
 if(result.success){const degree:5=result.degree;console.log(degree,result.controlPoints);}
 // @ts-expect-error knots deliberately removed from the public result
 console.log(result.knots);
 // @ts-expect-error goal argument required
 await generateSpline(start);
 // @ts-expect-error yaw required
 await generateSpline({x:0,y:0},goal);
}
void check;

