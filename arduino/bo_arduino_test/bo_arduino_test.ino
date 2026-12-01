#include <M5Unified.h>
#include <math.h>
#include <stdint.h>

constexpr int N=30, GRID=21;
constexpr float LS=0.25f, NOISE=1e-6f, KAPPA=2.0f;
struct Point { float x,y; };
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
static Point suggest() {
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
    bool seen=false; for(int t=0;t<n;t++) if(p.x==X[t].x && p.y==X[t].y){seen=true;break;} if(seen)continue;
    float mu=0,ss=0; for(int t=0;t<n;t++) k[t]=kernel(p,X[t]);
    for(int t=0;t<n;t++)mu+=k[t]*alpha[t];
    forward(k,v); for(int t=0;t<n;t++)ss+=v[t]*v[t];
    float lcb=mu-KAPPA*sqrtf(fmaxf(0.0f,1.0f-ss));
    if(lcb<best){best=lcb;pbest=p;}
  }
  return pbest;
}
static float objective(Point p){float a=p.x-0.7f,b=p.y-0.3f;return a*a+b*b;}
static void runTest(){
  const Point initial[]={{0,0},{0,1},{1,0},{1,1},{.5f,.5f}};
  n=0; int best=0; uint64_t total=0; uint32_t maximum=0;
  Serial.printf("# CPU_MHz=%u, grid=%d, float_bytes=%u\n",getCpuFrequencyMhz(),GRID,(unsigned)sizeof(float));
  Serial.println("trial,x,y,value,best_x,best_y,best_value,calc_ms,free_memory,calc_us,heap_before");
  for(int i=0;i<N;i++){
    M5.update(); uint32_t heap=ESP.getFreeHeap();
    uint32_t start=micros(); Point p=i<5?initial[i]:suggest(); uint32_t us=micros()-start;
    if(!isfinite(p.x)||!isfinite(p.y)){Serial.println("# ERROR: no finite candidate");return;}
    X[n]=p; Y[n]=objective(p); if(n==0||Y[n]<Y[best])best=n; n++;
    if(i>=5){total+=us;if(us>maximum)maximum=us;}
    Serial.printf("%d,%.4f,%.4f,%.8f,%.4f,%.4f,%.8f,%.3f,%u,%u,%u\n",n,p.x,p.y,Y[n-1],X[best].x,X[best].y,Y[best],us/1000.0,ESP.getFreeHeap(),us,heap);
    M5.Display.fillScreen(TFT_BLACK);M5.Display.setCursor(8,8);
    M5.Display.printf("Trial %d / %d\n\nx: %.4f y: %.4f\nBest: %.8f\nCalc: %.3f ms\n",n,N,p.x,p.y,Y[best],us/1000.0);
    delay(10);
  }
  Serial.printf("# total_ms=%.3f,max_ms=%.3f\n",total/1000.0,maximum/1000.0);
  M5.Display.fillScreen(TFT_BLACK);M5.Display.setCursor(8,8);
  M5.Display.printf("Complete\n\nBest x: %.4f\nBest y: %.4f\nf: %.8f\nTotal: %.3f ms\nMax: %.3f ms\n\nPress A to repeat",X[best].x,X[best].y,Y[best],total/1000.0,maximum/1000.0);
}
void setup(){auto cfg=M5.config();M5.begin(cfg);Serial.begin(115200);M5.Display.setRotation(1);M5.Display.setTextSize(2);M5.Display.setTextColor(TFT_WHITE,TFT_BLACK);M5.Display.fillScreen(TFT_BLACK);M5.Display.setCursor(8,8);M5.Display.println("BO benchmark\n\nOpen Serial 115200\nPress A to start");}
void loop(){M5.update();if(M5.BtnA.wasPressed())runTest();delay(10);}
