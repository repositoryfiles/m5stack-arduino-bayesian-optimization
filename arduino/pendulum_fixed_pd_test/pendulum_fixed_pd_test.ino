#include <M5Unified.h>
#include <math.h>
#include <stdint.h>
struct Result {const char* reason="Time limit";float rms=-1,initial=0,final=0,mn=0,mx=0,ma=0;int samples=0,eval=0,upright=0,rise=-1,command=0;uint32_t elapsed=0,maxdt=0;bool released=false;};
static Result trial(float initial, float kp, float kd);
#include <Wire.h>

// First upload with false: verifies IMU axis and motor communication without enabling output.
constexpr bool ENABLE_MOTION=true;
static TwoWire motors(0);
static bool busReady=false;
static float offset=0,bias=0;
static char path[64],summary[64];

static const char* header="phase,trial,x,y,kp,kd,reason,rms,cost,elapsed_ms,samples,initial_theta,final_theta,min_theta,max_theta,min_abs_theta,eval_samples,upright_ms,rise_ms,max_command,max_dt_ms,released,calc_ms";
static bool reg(uint8_t a,uint8_t r,uint32_t v,int bytes){
  motors.beginTransmission(a); motors.write(r); for(int i=0;i<bytes;i++) motors.write((uint8_t)(v>>(8*i))); return motors.endTransmission()==0;
}
static bool current(uint8_t a,int v){return reg(a,0xB0,(uint32_t)(int32_t)(v*100),4);}
static bool pairCurrent(int v){bool a=current(0x64,v);bool b=current(0x65,-v);return a&&b;}
static bool outputs(int v){bool a=reg(0x64,0,v,1);bool b=reg(0x65,0,v,1);return a&&b;}
static bool stopMotors(){if(!busReady)return false;bool a=pairCurrent(0);bool b=outputs(0);return a&&b;}
static void screen(uint16_t c,const char* msg){M5.Display.fillScreen(c);M5.Display.setTextColor(c==TFT_BLUE||c==TFT_RED?TFT_WHITE:TFT_BLACK,c);M5.Display.setCursor(8,8);M5.Display.println(msg);}
static bool abortPressed(){M5.update();return M5.BtnA.wasPressed()||M5.BtnA.isPressed();}
static void waitA(){while(!abortPressed())delay(10);while(abortPressed())delay(10);delay(100);M5.update();}
static bool imu(float &a,float &g){float x,y,z,gy,gz;bool ok=M5.Imu.getAccel(&x,&y,&z);ok=M5.Imu.getGyro(&g,&gy,&gz)&&ok;a=atan2f(y,z)*57.295779513f;return ok&&isfinite(a)&&isfinite(g);}
static bool calibrate(){offset=bias=0;for(int i=0;i<200;i++){float a,g;if(!imu(a,g)||abortPressed())return false;offset+=a;bias+=g;delay(10);}offset/=200;bias/=200;Serial.printf("# Offsets %.5f %.5f\n",offset,bias);return true;}
static bool waitAngle(float lo,float hi,uint32_t timeout,float &theta){uint32_t start=millis();while(millis()-start<timeout){uint32_t t=millis();float sum=0,mn=INFINITY,mx=-INFINITY,mg=0;int count=0;while(millis()-t<400){float a,g;if(abortPressed()||!imu(a,g))return false;a-=offset;sum+=a;mn=fminf(mn,a);mx=fmaxf(mx,a);mg=fmaxf(mg,fabsf(g-bias));count++;delay(10);}theta=sum/count;if(mg<=2&&mx-mn<=.5f&&fabsf(theta)>=lo&&fabsf(theta)<=hi)return true;}return false;}
static Result trial(float initial,float kp,float kd){Result r;r.initial=r.final=r.mn=r.mx=initial;r.ma=fabsf(initial);float angle,g;if(!imu(angle,g)){r.reason="IMU error";return r;}if(!ENABLE_MOTION||!pairCurrent(0)||!outputs(1)){r.reason="Motor enable error";stopMotors();return r;}screen(TFT_GREEN,"Running");uint32_t start=micros(),last=start,next=start+10000;float sum=0;while(true){while((int32_t)(next-micros())>0)delayMicroseconds(30);uint32_t now=micros(),dt=now-last,elapsed=now-start;last=now;if(dt>r.maxdt)r.maxdt=dt;if(!dt||dt>20000){r.reason="Cycle timeout";break;}if(abortPressed()){r.reason="Button A stop";break;}float a;if(!imu(a,g)){r.reason="IMU error";break;}g-=bias;float d=dt*1e-6f,alpha0=.5f/(.5f+d);angle=alpha0*(angle+g*d)+(1-alpha0)*a;float theta=angle-offset,absTheta=fabsf(theta);r.final=theta;r.mn=fminf(r.mn,theta);r.mx=fmaxf(r.mx,theta);r.ma=fminf(r.ma,absTheta);r.samples++;if(absTheta>=10){r.reason="Angle safety limit";break;}if(!r.released&&absTheta<=4.5f){r.released=true;r.rise=lroundf(elapsed/1000.f);}if(r.released&&absTheta>=6){r.reason="Fall";break;}if(!r.released&&elapsed>=1000000){r.reason="Rise failure";break;}if(elapsed>=1000000&&elapsed<=3000000){sum+=theta*theta;r.eval++;if(absTheta<2)r.upright++;}int cmd=(int)fmaxf(-200,fminf(200,-kp*theta-kd*g));if(abs(cmd)>r.command)r.command=abs(cmd);if(!pairCurrent(cmd)){r.reason="I2C error";break;}if(elapsed>=3000000)break;next+=10000;}
if(!stopMotors())r.reason="Motor stop error";r.elapsed=(micros()-start+500)/1000;if(!strcmp(r.reason,"Time limit")&&r.released&&r.eval>=190)r.rms=sqrtf(sum/r.eval);return r;}

void setup(){
 auto cfg=M5.config(); M5.begin(cfg); Serial.begin(115200); M5.Display.setRotation(1); M5.Display.setTextSize(2);
 busReady=motors.begin(32,33,100000); if(busReady)motors.setTimeOut(5);
 if(!stopMotors()||!reg(0x64,1,3,1)||!reg(0x65,1,3,1)||!M5.Imu.isEnabled()){stopMotors();screen(TFT_RED,"Init error");return;}
 screen(TFT_CYAN,"Wheels lifted!\nA: motor pulse"); waitA();
 bool ok=pairCurrent(0)&&outputs(1)&&pairCurrent(50);
 uint32_t t=millis(); while(ok&&millis()-t<300){if(abortPressed()){ok=false;break;}delay(5);}
 bool off=stopMotors(); if(!ok||!off){screen(TFT_RED,"Motor test stopped");return;}
 screen(TFT_YELLOW,"Check direction / stop\nReset if incorrect\nA: continue");waitA();
 screen(TFT_CYAN,"Upright: press A");waitA();if(!calibrate()){stopMotors();screen(TFT_RED,"Calibration error");return;}
 Serial.println("trial,kp,kd,reason,rms,eval_samples,max_dt_ms,rise_ms");
 float sum=0;int success=0;
 for(int i=1;i<=5;i++){
 screen(TFT_BLUE,"On bumper: press A");M5.Display.printf("Trial %d/5",i);waitA();float initial;
 if(!waitAngle(5,8,30000,initial)){stopMotors();screen(TFT_RED,"Start timeout / abort");return;}
 Result r=trial(initial,56,1.6f);
 Serial.printf("%d,56,1.6,%s,%.7f,%d,%.3f,%d\n",i,r.reason,r.rms,r.eval,r.maxdt/1000.f,r.rise);
 if(r.rms>=0){sum+=r.rms;success++;}else if(strcmp(r.reason,"Fall")&&strcmp(r.reason,"Rise failure")){stopMotors();screen(TFT_RED,r.reason);return;}
 screen(TFT_YELLOW,"Trial ended");M5.Display.printf("%s\nRMS %.3f\nMotors OFF",r.reason,r.rms);delay(1500);
 }
 if(!stopMotors()){screen(TFT_RED,"Motor stop error");return;}
 screen(TFT_BLACK,"");M5.Display.setTextColor(TFT_WHITE,TFT_BLACK);M5.Display.println("Complete");M5.Display.printf("Success %d/5\n",success);if(success)M5.Display.printf("Mean RMS %.3f\n",sum/success);Serial.printf("# success=%d/5,mean_success_rms=%.7f\n",success,success?sum/success:-1.f);
}
void loop(){M5.update();delay(20);}
