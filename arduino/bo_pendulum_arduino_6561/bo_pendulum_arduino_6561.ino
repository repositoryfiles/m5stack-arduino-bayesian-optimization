#include <M5Unified.h>
#include <math.h>
#include <stdint.h>

constexpr int N=30, GRID=81;
constexpr float LS=0.25f, NOISE=0.01f, KAPPA=2.0f;
struct Point { float x,y; };
struct Result {const char* reason="Time limit";float rms=-1,initial=0,final=0,mn=0,mx=0,ma=0;int samples=0,eval=0,upright=0,rise=-1,command=0;uint32_t elapsed=0,maxdt=0;bool released=false;};
static Result trial(float initial, float kp, float kd);
static float kernel(Point a, Point b);
static Point suggest(bool prediction);
static Point X[N];
static float Y[N], K[N][N], L[N][N], y_norm[N], alpha[N], k[N], v[N], z[N];
static int n=0;
static float kernel(Point a, Point b) {
  float dx=a.x-b.x, dy=a.y-b.y;
  return expf(-(dx*dx+dy*dy)/(2*LS*LS));
}
static void forward(const float *b,float *out) {
  for(int i=0;i<n;i++) { float s=b[i]; for(int j=0;j<i;j++) s-=L[i][j]*out[j]; out[i]=s/L[i][i]; }
}
static Point suggest(bool prediction=false) {
  for(int i=0;i<n;i++) { for(int j=0;j<=i;j++) K[i][j]=K[j][i]=kernel(X[i],X[j]); K[i][i]+=NOISE; }
  for(int i=0;i<n;i++) for(int j=0;j<=i;j++) {
    float s=K[i][j]; for(int t=0;t<j;t++) s-=L[i][t]*L[j][t];
    L[i][j]=(i==j)?sqrtf(fmaxf(s,1e-12f)):s/L[j][j];
  }
  float mean=0,sd=0; for(int i=0;i<n;i++) mean+=Y[i]; mean/=n;
  for(int i=0;i<n;i++){float d=Y[i]-mean; sd+=d*d;} sd=fmaxf(sqrtf(sd/n),1e-8f);
  for(int i=0;i<n;i++) y_norm[i]=(Y[i]-mean)/sd;
  forward(y_norm,z);
  for(int i=n-1;i>=0;i--){float s=z[i];for(int j=i+1;j<n;j++)s-=L[j][i]*alpha[j];alpha[i]=s/L[i][i];}
  float best=INFINITY; Point pbest={NAN,NAN};
  for(int i=0;i<GRID;i++) for(int j=0;j<GRID;j++) {
    Point p={(float)i/(GRID-1),(float)j/(GRID-1)};
    bool seen=false; for(int t=0;t<n;t++) if(p.x==X[t].x && p.y==X[t].y){seen=true;break;} if(seen && !prediction)continue;
    float mu=0,ss=0; for(int t=0;t<n;t++) k[t]=kernel(p,X[t]);
    for(int t=0;t<n;t++)mu+=k[t]*alpha[t];
    forward(k,v); for(int t=0;t<n;t++)ss+=v[t]*v[t];
    float lcb=prediction ? mu : mu-KAPPA*sqrtf(fmaxf(0.0f,1.0f-ss));
    if(lcb<best){best=lcb;pbest=p;}
  }
  return pbest;
}
#include <Wire.h>
#include <LittleFS.h>
// First upload with false: verifies IMU axis and motor communication without enabling output.
constexpr bool ENABLE_MOTION=true;
static TwoWire motors(0);
static bool busReady=false;
static float offset=0,bias=0;
static char path[64],summary[64];
static File logFile;
static bool fsReady=false;
static bool formatAllowed=false;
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
static bool execute(Point p,int trialNo,const char* phase,float calc,float &cost){float kp=80*p.x,kd=4*p.y,initial;screen(TFT_BLUE,"Waiting for start angle");M5.Display.printf("%s %d\nKp %.1f Kd %.2f",phase,trialNo,kp,kd);if(!waitAngle(5,8,30000,initial))return false;Result r=trial(initial,kp,kd);bool fatal=strcmp(r.reason,"Fall")&&strcmp(r.reason,"Rise failure")&&r.rms<0;cost=r.rms>=0?r.rms:10;char cs[24];if(fatal)cs[0]=0;else snprintf(cs,sizeof(cs),"%.7f",cost);char row[512];snprintf(row,sizeof(row),"%s,%d,%.4f,%.4f,%.4f,%.4f,%s,%.7f,%s,%lu,%d,%.6f,%.6f,%.6f,%.6f,%.6f,%d,%d,%d,%d,%.3f,%s,%.3f",phase,trialNo,p.x,p.y,kp,kd,r.reason,r.rms,cs,(unsigned long)r.elapsed,r.samples,r.initial,r.final,r.mn,r.mx,r.ma,r.eval,r.upright*10,r.rise,r.command,r.maxdt/1000.f,r.released?"True":"False",calc);Serial.println(row);if(!logFile.println(row))return false;logFile.flush();if(fatal)return false;screen(TFT_YELLOW,"Waiting for bumper");if(!waitAngle(5,9,15000,initial))return false;delay(300);return true;}
static bool run(){n=0;screen(TFT_CYAN,"Upright: press A");waitA();screen(TFT_YELLOW,"Calibrating");if(!calibrate())return false;screen(TFT_CYAN,"On bumper: press A");waitA();int id=1;do{snprintf(path,sizeof(path),"/bo_pendulum_arduino_6561_%03d.csv",id);snprintf(summary,sizeof(summary),"/bo_pendulum_arduino_6561_%03d_summary.csv",id++);}while(LittleFS.exists(path)||LittleFS.exists(summary));logFile=LittleFS.open(path,"w");if(!logFile)return false;if(!logFile.println(header))return false;logFile.flush();Serial.println(header);const Point init[]={{0,0},{0,1},{1,0},{1,1},{.5f,.5f},{.5f,.25f}};float total=0,maximum=0;for(int i=0;i<30;i++){screen(TFT_CYAN,"Optimizing");uint32_t t=micros();Point p=i<6?init[i]:suggest();float calc=(micros()-t)/1000.f;if(i>=6){total+=calc;maximum=fmaxf(maximum,calc);}if(abortPressed()||!isfinite(p.x)||!isfinite(p.y))return false;float cost;if(!execute(p,i+1,i<6?"initial":"bayes",calc,cost))return false;X[n]=p;Y[n++]=cost;}
int best=0;for(int i=1;i<n;i++)if(Y[i]<Y[best])best=i;if(Y[best]>=10)return false;screen(TFT_CYAN,"Predicting best");uint32_t t=micros();Point candidates[2]={X[best],suggest(true)};float pred=(micros()-t)/1000.f;if(abortPressed()||!isfinite(candidates[1].x)||!isfinite(candidates[1].y))return false;int count=(candidates[0].x==candidates[1].x&&candidates[0].y==candidates[1].y)?1:2;screen(TFT_BLUE,"Press A for validation");waitA();float sums[2]={};int success[2]={},number=30;const char* phases[]={"check_measured","check_predicted"};for(int r=0;r<5;r++)for(int i=0;i<count;i++){float cost;if(!execute(candidates[i],++number,phases[i],r==0&&i==1?pred:0,cost))return false;sums[i]+=cost;if(cost<10)success[i]++;}int selected=-1;for(int i=0;i<count;i++)if(success[i]==5&&(selected<0||sums[i]<sums[selected]))selected=i;logFile.close();File f=LittleFS.open(summary,"w");if(!f)return false;f.println("candidate,kp,kd,mean_cost,mean_rms,successes,trials,selected,bo_total_ms,bo_max_ms,prediction_ms");for(int i=0;i<count;i++){char rms[24]={};if(success[i]==5)snprintf(rms,sizeof(rms),"%.7f",sums[i]/5);if(!f.printf("%s,%.4f,%.4f,%.7f,%s,%d,5,%d,%.3f,%.3f,%.3f\n",phases[i],80*candidates[i].x,4*candidates[i].y,sums[i]/5,rms,success[i],i==selected,total,maximum,pred)){f.close();return false;}}f.close();Serial.printf("# BO total_ms=%.3f,max_ms=%.3f,prediction_ms=%.3f\n",total,maximum,pred);screen(TFT_BLACK,"");M5.Display.setTextColor(TFT_WHITE,TFT_BLACK);M5.Display.setCursor(8,8);M5.Display.println("Complete");if(selected>=0)M5.Display.printf("Kp %.1f Kd %.2f\nMean RMS %.3f deg\nSuccess 5/5\n%s\n",80*candidates[selected].x,4*candidates[selected].y,sums[selected]/5,phases[selected]);else M5.Display.println("No recommended gain");M5.Display.printf("BO %.1f ms\nCSV saved\nReset for next set",total);return true;}
void setup(){auto cfg=M5.config();M5.begin(cfg);Serial.begin(115200);M5.Display.setRotation(1);M5.Display.setTextSize(2);busReady=motors.begin(32,33,100000);if(busReady)motors.setTimeOut(5);bool stopped=stopMotors();bool mode=stopped&&reg(0x64,1,3,1)&&reg(0x65,1,3,1);if(!mode||!M5.Imu.isEnabled()){screen(TFT_RED,"Motor/IMU init error");return;}if(!ENABLE_MOTION){screen(TFT_CYAN,"SAFE TEST: output OFF");return;}fsReady=LittleFS.begin(false);if(!fsReady){formatAllowed=true;screen(TFT_RED,"LittleFS mount failed\nSerial: FORMAT CONFIRM");Serial.println("# Backup data before formatting filesystem. Send FORMAT CONFIRM only if safe to erase filesystem, then reset.");return;}bool ok=run();if(logFile)logFile.close();bool off=stopMotors();if(!ok||!off){Serial.println("# Experiment aborted; partial CSV may be available");screen(TFT_RED,"Stopped: inspect Serial");}}
void loop(){M5.update();if(!ENABLE_MOTION&&busReady){float a,g;if(imu(a,g)){M5.Display.fillRect(0,45,320,80,TFT_CYAN);M5.Display.setCursor(8,45);M5.Display.printf("Angle %.2f deg\nGyro X %.2f dps",a,g);Serial.printf("# Angle %.3f Gyro %.3f\n",a,g);}}if(Serial.available()){String cmd=Serial.readStringUntil('\n');cmd.trim();if(cmd=="FORMAT CONFIRM"&&formatAllowed){formatAllowed=false;if(stopMotors()&&LittleFS.begin(true)){fsReady=true;Serial.println("# Filesystem ready. Reset to start.");screen(TFT_YELLOW,"Filesystem ready\nReset to start");}else Serial.println("# Filesystem initialization failed");}else if(cmd=="LIST"&&fsReady){File root=LittleFS.open("/");File f=root.openNextFile();while(f){Serial.println(f.name());f=root.openNextFile();}}else if(cmd.startsWith("READ ")&&fsReady){File f=LittleFS.open(cmd.substring(5).c_str(),"r");if(f){while(f.available())Serial.write(f.read());f.close();}else Serial.println("# File not found");}}delay(200);}
