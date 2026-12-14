// PC unit test for level_filter.h: g++ -O2 -std=c++17 level_filter_test.cpp -o t && ./t
#include <cstdio>
#include <random>
#include <vector>
#include <string>
#include "../src/level_filter.h"
using namespace lf;
static float pctOf(float cm){ if(isnan(cm)) return NAN; float p=(90.f-cm)/70.f*100.f; return p<0?0:p>100?100:p; }
static const float TOP_CM = 25.5f;
static float reported(const Tracker& t){ float cm=t.cm(); float p=pctOf(cm); if(!isnan(cm) && cm<=TOP_CM && t.byTrack() && p<95.f) p=95.f; return p; }
std::mt19937 rng(7);
static float g(float m,float s){ std::normal_distribution<float> d(m,s); return d(rng);} 
static float u(){ std::uniform_real_distribution<float> d(0,1); return d(rng);} 
int fails=0;
#define CHECK(c,msg) do{ if(!(c)){ printf("FAIL: %s\n", msg); fails++; } else printf("ok:   %s\n", msg);}while(0)
// waterAt(t_ms) -> water distance (NAN none); farShare(t) share of pings from water; near artefact 26.1
template<class W, class S>
struct Run { float minCm=1e9,maxCm=-1e9; int jumps=0; float maxStep=0; float alarmFirstWater=NAN; uint32_t alarmAt=0; float lastCm=NAN; int faults=0; std::vector<float> trace; };
template<class W,class S>
Run<W,S> sim(Tracker& t, uint32_t durMs, W water, S share, float nearCm=26.1f, float noEcho=0.03f, uint32_t t0=0, bool print=false){
  Run<W,S> r; float prev=NAN;
  for(uint32_t ms=t0; ms<t0+durMs; ms+=200){
    float w=water(ms); float sh=share(ms); float x;
    if(u()<noEcho) x=NAN; else if(!isnan(w) && w>nearCm+0.8f && u()<sh) x=g(w,0.22f); else if(!isnan(w) && w<=nearCm+0.8f) x = (u()<0.5f? g(nearCm,0.3f): g(std::max(w,24.0f),0.3f)); else x=g(nearCm,0.3f);
    t.addPing(ms,x);
    if(ms%1000==0){ t.update(ms); float c=t.cm(); if(!isnan(c)){ r.minCm=std::min(r.minCm,c); r.maxCm=std::max(r.maxCm,c); if(!isnan(prev)) r.maxStep=std::max(r.maxStep,fabsf(c-prev)); prev=c; float p=reported(t); if(p>=95.f && !r.alarmAt){ r.alarmAt=ms; r.alarmFirstWater=w; } } else if(t.fault()) r.faults++;
      if(print && ms%60000==0) printf("   t=%5us water=%6.2f cm=%6.2f pct=%5.1f stable=%d byTrack=%d clusters=%d\n", ms/1000, w, c, reported(t), t.stable(ms), t.byTrack(), t.clusters()); r.lastCm=c; }
  }
  r.jumps=t.jumps(); return r; }
int main(){
  // 1. real tank today: water 46.4, near artefact share flips 26% <-> 81% every 2 min, 30 min
  { Tracker t; auto r=sim(t, 1800000, [](uint32_t){return 46.4f;}, [](uint32_t ms){ return ((ms/120000)%2)?0.19f:0.74f; });
    printf("[steady] cm range %.2f..%.2f maxStep %.2f jumps %d last %.2f pct %.1f\n", r.minCm,r.maxCm,r.maxStep,r.jumps,r.lastCm, pctOf(r.lastCm));
    CHECK(r.minCm>45.8f && r.maxCm<47.0f, "steady: stays on the water cluster (no 26 cm jumps)");
    CHECK(r.maxStep<=0.6f, "steady: published value moves by <=0.6 cm per second");
    CHECK(r.jumps==0, "steady: no jumps"); }
  // 2. boot while near share is 81%
  { Tracker t; auto r=sim(t, 60000, [](uint32_t){return 46.4f;}, [](uint32_t){return 0.19f;});
    printf("[boot near-dominant] first valid range %.2f..%.2f\n", r.minCm, r.maxCm);
    CHECK(r.minCm>45.8f, "boot with 81% near echoes still locks on the water (farthest strong cluster)"); }
  // 3. filling 70 -> 22 cm at 3 cm/min (16 min), near artefact 50% while water is below it
  { Tracker t; auto water=[](uint32_t ms){ float w=70.f-3.f*(ms/60000.f); return w<22.f?22.f:w; };
    auto r=sim(t, 1260000, water, [](uint32_t){return 0.5f;}, 26.1f, 0.03f, 0, true);
    printf("[fill 3cm/min] min %.2f alarmAt %us water at alarm %.2f\n", r.minCm, r.alarmAt/1000, r.alarmFirstWater);
    float lag = 0; // check lag at t=600s
    CHECK(r.minCm<27.5f, "fill: track follows the water up to the sensor's near limit");
    CHECK(r.jumps==0, "fill: followed continuously (no jumps)"); }
  // 3b. lag check: fill 60->40 at 3 cm/min, compare at end
  { Tracker t; auto water=[](uint32_t ms){ return 60.f-3.f*(ms/60000.f); };
    auto r=sim(t, 400000, water, [](uint32_t){return 0.6f;});
    float w=60.f-3.f*(399000/60000.f); printf("[lag] water %.2f shown %.2f\n", w, r.lastCm);
    CHECK(fabsf(r.lastCm-w)<1.5f, "fill: shown level lags the water by <1.5 cm at 3 cm/min"); }
  // 3c. fast fill 10 cm/min
  { Tracker t; auto water=[](uint32_t ms){ return 80.f-10.f*(ms/60000.f); };
    auto r=sim(t, 240000, water, [](uint32_t){return 0.6f;});
    float w=80.f-10.f*(239000/60000.f); printf("[fast fill 10cm/min] water %.2f shown %.2f jumps %d\n", w, r.lastCm, r.jumps);
    CHECK(fabsf(r.lastCm-w)<4.0f && r.jumps==0, "fast fill (10 cm/min) is still followed"); }
  // 4. draining 30 -> 85 at 5 cm/min
  { Tracker t; t.force(30.f,0); auto water=[](uint32_t ms){ float w=30.f+5.f*(ms/60000.f); return w>85.f?85.f:w; };
    auto r=sim(t, 720000, water, [](uint32_t){return 0.6f;});
    printf("[drain] last %.2f jumps %d\n", r.lastCm, r.jumps);
    CHECK(fabsf(r.lastCm-85.f)<1.0f, "drain: followed down to 85 cm"); }
  // 5. water echo vanishes for 90 s (only near echoes): must not jump to 26 cm
  { Tracker t; auto r1=sim(t, 120000, [](uint32_t){return 46.4f;}, [](uint32_t){return 0.5f;});
    auto r=sim(t, 90000, [](uint32_t){return 46.4f;}, [](uint32_t){return 0.0f;}, 26.1f, 0.03f, 120000);
    printf("[gap 90s] range %.2f..%.2f fault=%d\n", r.minCm, r.maxCm, t.fault());
    CHECK(r.minCm>45.8f || isnan(r.lastCm), "water echo gone 90 s: never shows the 26 cm near echo"); }
  // 6. water echo gone for 10 min -> accepted as a real change only after the travel time
  { Tracker t; sim(t, 120000, [](uint32_t){return 46.4f;}, [](uint32_t){return 0.5f;});
    auto r=sim(t, 600000, [](uint32_t){return 46.4f;}, [](uint32_t){return 0.0f;}, 26.1f, 0.03f, 120000);
    printf("[gone 10 min] last %.2f jumps %d byTrack %d pct %.1f\n", r.lastCm, r.jumps, t.byTrack(), reported(t));
    CHECK(isnan(r.lastCm) || reported(t)<95.f, "after a jump to the near echo the 95% rule is NOT triggered (needs continuous tracking)"); }
  // 7. no echo at all -> fault after 60 s
  { Tracker t; sim(t, 60000, [](uint32_t){return 46.4f;}, [](uint32_t){return 0.6f;});
    auto r=sim(t, 90000, [](uint32_t){return NAN;}, [](uint32_t){return 0.f;}, 26.1f, 1.0f, 60000);
    CHECK(t.fault() && isnan(t.cm()), "no echo for >60 s: fault, value dropped"); }

// 8. replay of the REAL raw pings captured from the tank on 2026-12-14 (1 Hz HTTP "raw", repeated 5x per second)
  { FILE* f=fopen("real_raw.txt","r"); std::vector<float> v; float x; if(f){ while(fscanf(f,"%f",&x)==1) v.push_back(x); fclose(f);} 
    Tracker t; float mn=1e9,mx=-1e9; int cnt=0; uint32_t ms=0;
    for(int rep=0; rep<3; rep++) for(float r: v){ for(int k=0;k<5;k++){ t.addPing(ms, k==0? r : (u()<0.5f? r : g(r,0.2f))); ms+=200; if(ms%1000==0){ t.update(ms); float c=t.cm(); if(!isnan(c)){ mn=std::min(mn,c); mx=std::max(mx,c); cnt++; } } } }
    printf("[real replay] %zu raw values x3, outputs %d, range %.2f..%.2f, pct %.1f\n", v.size(), cnt, mn, mx, pctOf(t.cm()));
    CHECK(cnt>0 && mn>45.5f && mx<47.0f, "real capture: output stays on 46.x cm (near echoes ignored)"); }
  printf("\n%d failure(s)\n", fails);
  return fails?1:0;
}

