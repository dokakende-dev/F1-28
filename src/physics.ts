// 2026-os F1-szerű autó: 768 kg, ~700 kW, CdA 1.3, lefelé szorítóerő -> sebességfüggő tapadás. Minden csapatnak azonos.
export interface CarState{x:number;z:number;h:number;vx:number;vz:number;steer:number;r:number}
export interface Input{t:number;b:number;s:number}
export interface Opts{tc:number;abs:number;ba:number;sens:number;cap:number;surf:number;drag:number}
export const G=9.81,M=768,PW=665e3,CDA=1.3,RHO=1.2;
const dragA=(v:number)=>0.5*RHO*CDA*v*v/M;
const net=(v:number)=>Math.min(PW/(M*Math.max(v,6)),G*1.3*(1+v*v/6000))-dragA(v);
export const VTOP=(()=>{let a=40,b=150;for(let i=0;i<40;i++){const m=(a+b)/2;if(net(m)>0)a=m;else b=m}return a})(); // ~340 km/h
export const GEARV=[.27,.38,.48,.58,.68,.78,.88,1].map(x=>x*VTOP);
export const accelAt=(v:number)=>Math.max(0.3,net(v));
export const brakeAt=(v:number)=>G*(1.7+v*v/2300)+dragA(v);
export const latAt=(v:number)=>G*(1.9+v*v/1900);
export const cornerV=(k:number)=>{const e=k-G/1900;return e<=1e-5?VTOP:Math.min(VTOP,Math.sqrt(1.9*G/e))};
export function step(c:CarState,i:Input,dt:number,o:Opts){
 let sh=Math.sin(c.h),ch=Math.cos(c.h),f=c.vx*sh+c.vz*ch;
 const tr=G*1.3*(1+f*f/6000)*o.surf,pw=PW/(M*Math.max(f,6));
 const loss=Math.min(0.7,i.t*Math.min(1,pw/tr)*(0.3+Math.abs(c.r)*0.5)*(1-o.tc/2)*0.8); // kerékpörgés (TC csökkenti)
 let a=0;
 if(i.t>0&&f<o.cap)a+=i.t*Math.min(pw,tr)*(1-loss*0.5);
 a-=dragA(f)*Math.sign(f)+(i.t?0.6:2.2)*Math.sign(f);
 if(i.b>0)a-=f>0.5?i.b*brakeAt(f)*[1,1.08,1.15][o.ba]*(o.abs?1:0.8)*o.surf:3*i.b;
 const rho=Math.min(1,Math.abs(a)/(G*3)),aL=latAt(f)*o.surf*Math.sqrt(1-0.5*rho*rho)*(1-loss*0.6); // súrlódási kör
 const af=Math.max(Math.abs(f),3),rMax=Math.min(af*0.091,aL*0.98/af),sg=f<-0.5?-1:1;
 c.r+=(i.s*Math.min(rMax*o.sens,aL*0.98/af)*sg-c.r)*Math.min(1,dt*(i.s?8:6));
 c.h+=c.r*dt;sh=Math.sin(c.h);ch=Math.cos(c.h);
 f=c.vx*sh+c.vz*ch;let l=c.vx*ch-c.vz*sh;
 const lock=!o.abs&&i.b>0.5&&f>30;
 l*=Math.exp(-(lock?1.6:6.5)*Math.min(1,o.surf+0.4)*(1-loss*0.7)*dt);
 f+=a*dt-o.drag*Math.sign(f)*dt;f=Math.max(f,-8);
 c.steer=Math.atan(c.r*3.4/af);
 c.vx=f*sh+l*ch;c.vz=f*ch-l*sh;c.x+=c.vx*dt;c.z+=c.vz*dt;}
