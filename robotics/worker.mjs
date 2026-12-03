import {icp} from './registration.mjs';
self.onmessage=({data})=>{try{postMessage({token:data.token,result:icp(data.source,data.target,undefined,data.iterations)})}catch(e){postMessage({token:data.token,error:e.message})}};
