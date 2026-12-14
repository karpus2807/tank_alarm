#include <cstdio>
#include <cmath>
#include <cstdlib>
#include <cstdint>
#include "../src/level_filter.h"
int main(){ srand(7); lf::Tracker t; uint32_t lock=0; float last=0; int j=0;
 for(uint32_t now=0; now<20*60000; now+=200){
   double ph=sin(now/60000.0*6.283); double pf=0.195+0.155*ph;
   float cm = (rand()/(double)RAND_MAX < pf) ? 46.4f+((rand()%40)-20)/100.f : 26.1f+((rand()%60)-30)/100.f;
   t.addPing(now,cm); if(now%1000==0){ t.update(now); if(t.valid()){ last=t.cm(); if(!lock && fabs(last-46.4)<1) lock=now; } }
   if(now%120000==0) printf("t=%us cm=%.1f valid=%d jumps=%u\n",now/1000,t.valid()?t.cm():-1,t.valid(),(unsigned)t.jumps());
 }
 printf("lock at %us final %.2f\n",lock/1000,last); }
