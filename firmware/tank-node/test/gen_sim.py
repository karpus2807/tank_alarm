#!/usr/bin/env python3
"""Build a host-side simulation of the tank range filter from src/main.cpp.

Extracts the real filter functions (no copies by hand), feeds them ping
sequences resampled from the live raw distribution, and prints the result.
Usage: python3 gen_sim.py [path/to/main.cpp]  -> writes sim.cpp, then g++.
"""
import sys, csv, os, random
here = os.path.dirname(os.path.abspath(__file__))
src_path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(here, "..", "src", "main.cpp")
src = open(src_path).read()

def cut(a, b):
    i = src.index(a); j = src.index(b, i); return src[i:j]

new = "NEAR_GATE_MARGIN_CM" in src
parts = [cut("static void sortFloats", "static bool captureLevel(float* measured, char* err, size_t errN);")]
if new:
    parts.append(cut("static const float NEAR_GATE_MARGIN_CM", "static float pingCm()"))
else:
    parts.append(cut("static bool echoOk", "static float pingCm()"))
parts.append(cut("static const int HIGH_N", "static bool captureLevel(float* measured, char* err, size_t errN) {"))
end_marker = "// One status line every 5 s" if "// One status line every 5 s" in src else "static bool levelIsWet"
parts.append(cut("static void acceptSample", end_marker))
body = "".join(parts)
if "serviceFault" not in body:
    body += "static void serviceFault(uint32_t){}\n"

# live raw values (HTTP 'raw' = last ping at poll time)
raws = []
for f in ("live-monitor-2026-12-05.csv", "live-monitor-2026-12-05-run2.csv"):
    p = os.path.join(here, "..", "..", "..", "release", f)
    if os.path.exists(p):
        for r in csv.DictReader(open(p)):
            if r["http_ok"] == "1":
                raws.append(float(r["raw"]))
run2 = []
p = os.path.join(here, "..", "..", "..", "release", "live-monitor-2026-12-05-run2.csv")
for r in csv.DictReader(open(p)):
    if r["http_ok"] == "1":
        run2.append(float(r["raw"]))

hdr = r'''
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <vector>
#include <random>
using std::isnan;
static void delay(int) {}
struct Cfg { float emptyCm = 90, fullCm = 20; }; static Cfg cfg;
static bool verbose = false;
#define LOG(...) do { if (verbose) printf(__VA_ARGS__); } while (0)
#define LOGLN(m) do { if (verbose) printf("%s\n", m); } while (0)
static const int DIST_RING = 11;
static float distRing[DIST_RING]; static uint8_t distN = 0, distI = 0;
static float smoothCm = NAN, rawCm = NAN, spreadCm = 0; static bool readingStable = false;
static uint32_t tightSince = 0, lastAccept = 0; static float outAnchor = NAN; static uint8_t outRun = 0;
static float riseAnchor = NAN; static uint8_t riseRun = 0;
static const int NEAR_N = 4; static float nearVals[NEAR_N]; static uint8_t nearRun = 0;
static const uint32_t FAULT_MS = 30000; static bool sensorFault = false; static bool levelWet = false;
static uint16_t batchTries = 0, batchNear = 0, batchValid = 0; static uint8_t lastNearPct = 0, lastValidPct = 0;
static std::mt19937 rng(12345);
static std::vector<float> pool;      // empirical pings
static float realCm = NAN;           // if set, fraction realFrac of pings return the real surface
static float realFrac = 0;
static float pingCm() {
  float d;
  std::uniform_real_distribution<float> u(0, 1);
  if (!isnan(realCm) && u(rng) < realFrac) d = realCm + (u(rng) - 0.5f) * 0.8f;
  else d = pool[rng() % pool.size()];
  rawCm = d;
  if (d < 20.0f || d > 412.0f) return NAN;   // same as us<1164 / >24000
  return d;
}
static float distanceToPercent(float cm) {
  if (isnan(cm) || !(cfg.emptyCm > cfg.fullCm)) return NAN;
  float pct = (cfg.emptyCm - cm) / (cfg.emptyCm - cfg.fullCm) * 100.0f;
  if (pct < 0) pct = 0; if (pct > 100) pct = 100; return pct;
}
'''
def arr(name, vals):
    return f"static const float {name}[] = {{{','.join(f'{v:.1f}f' for v in vals)}}};\n"
data = arr("ALL_RAW", raws) + arr("RUN2_RAW", run2)
main = r'''
static void reset() {
  distN = distI = 0; smoothCm = NAN; spreadCm = 0; readingStable = false; tightSince = lastAccept = 0;
  outAnchor = NAN; outRun = 0; riseAnchor = NAN; riseRun = 0; nearRun = 0; sensorFault = false;
}
static void runCase(const char* name, const float* src, int n, float rc, float rf, float empty, float full, int seconds) {
  reset(); cfg.emptyCm = empty; cfg.fullCm = full;
  pool.assign(src, src + n); realCm = rc; realFrac = rf;
  uint32_t now = 1000; int okN = 0, faultN = 0, total = 0; double pctSum = 0; int pctN = 0;
  for (int t = 0; t < seconds * 1000; t += 10) {
    now += 10;
    // call the loop pieces every 10 ms like loop()
    serviceRange(now);
    serviceFault(now);
    if (t % 1000 == 0 && t > 60000) {   // sample once a second after a 60 s warm-up
      total++;
      bool ok = readingStable && !isnan(smoothCm);
      if (ok) okN++;
      if (sensorFault) faultN++;
      float p = distanceToPercent(smoothCm);
      if (!isnan(p)) { pctSum += p; pctN++; }
    }
  }
  printf("%-52s cm=%6.1f pct=%6.1f ok=%5.1f%% fault=%5.1f%% mean_pct=%s near%%=%u valid%%=%u\n", name,
         isnan(smoothCm) ? -1.0f : smoothCm, isnan(distanceToPercent(smoothCm)) ? -1.0f : distanceToPercent(smoothCm),
         100.0 * okN / total, 100.0 * faultN / total,
         pctN ? std::to_string(pctSum / pctN).substr(0,5).c_str() : "n/a", lastNearPct, lastValidPct);
}
#include <string>
int main() {
  const int nAll = sizeof(ALL_RAW) / sizeof(ALL_RAW[0]);
  const int nR2 = sizeof(RUN2_RAW) / sizeof(RUN2_RAW[0]);
  printf("pool: all=%d run2=%d\n", nAll, nR2);
  runCase("live pings (run1+run2), cal 80/20.5", ALL_RAW, nAll, NAN, 0, 80, 20.5, 300);
  runCase("live pings (run1+run2), cal 90/20", ALL_RAW, nAll, NAN, 0, 90, 20, 300);
  runCase("run2 pings only (13:00), cal 90/20", RUN2_RAW, nR2, NAN, 0, 90, 20, 300);
  runCase("run2 + real 55cm on 10% of pings, 90/20", RUN2_RAW, nR2, 55, 0.10f, 90, 20, 300);
  runCase("run2 + real 55cm on 5% of pings, 90/20", RUN2_RAW, nR2, 55, 0.05f, 90, 20, 300);
  runCase("run2 + real 55cm on 3% of pings, 90/20", RUN2_RAW, nR2, 55, 0.03f, 90, 20, 300);
  runCase("run2 + real 37.5cm on 10% of pings, 90/20", RUN2_RAW, nR2, 37.5f, 0.10f, 90, 20, 300);
  runCase("clean: real 55cm on 100% of pings, 90/20", RUN2_RAW, nR2, 55, 1.0f, 90, 20, 300);
}
'''
open(os.path.join(here, "sim.cpp"), "w").write(hdr + data + body + main)
print("wrote sim.cpp; new filter:", new)
