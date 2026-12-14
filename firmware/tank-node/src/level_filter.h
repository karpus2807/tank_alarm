#pragma once
// Level tracker for a top-mounted JSN-SR04T (redesign 2026-12-14).
//
// Why: on this tank the sensor returns two stable echo clusters: the water
// (46.4 cm, sd 0.22 in the 2026-12-14 capture) and a fixed near echo at
// 25-27 cm (ring-down / side lobe off the lid or level switch). Its share
// changes over time (26% at 19:50, 81% at 20:23), so a plain median or
// "majority vote" flips between them and the reading jumps by ~20 cm.
//
// How:
//  * every ping (valid 20..120 cm, else counted as invalid) goes into a
//    20 s history;
//  * once per update the valid pings are clustered (sorted, split at gaps
//    > 1.5 cm);
//  * the track follows the cluster NEAREST to the tracked level (within
//    trackWin cm). The water surface moves continuously, so a real fill or
//    drain stays inside that window from update to update;
//  * a cluster far from the track (a jump) is accepted only when the old
//    track has had no echoes for the time the water would need to travel
//    that far at maxRate cm/min (at least minJumpMs), and the new cluster
//    persisted that long. A side-lobe that comes and goes never qualifies;
//  * a fresh start (boot, after a fault) picks the FARTHEST strong cluster:
//    from a sensor on the lid, the water is the farthest strong reflector,
//    anything nearer is structure or ringing;
//  * output: smoothed (alpha), slew-limited (slewCmPerMin), published with a
//    deadband so the shown cm / % do not flicker.
// Pure C++ (no Arduino), so it is unit tested on the PC (test/level_filter_test.cpp).
#include <math.h>
#include <stdint.h>
#include <string.h>

namespace lf {

struct Params {
  float minCm = 20.0f;            // nearer = probe ringing, invalid
  float maxCm = 120.0f;           // tank is 100 cm deep (+ margin)
  float clusterGap = 1.5f;        // cm between neighbours inside one cluster
  float trackWin = 2.5f;          // cm around the track that still counts as "the water"
  float maxRateCmPerMin = 4.0f;   // fastest real level change, for jump acceptance
  float slewCmPerMin = 30.0f;     // hard limit on how fast the output may move
  uint32_t windowMs = 20000;      // ping history used for clustering
  uint8_t minSharePct = 6;        // strong cluster: share of valid pings in the window
                                  // (live tank 14 Dec: the real 46 cm echo is only 4..35% of pings)
  uint8_t minCount = 4;           // strong cluster: at least this many pings
  uint8_t supportCount = 2;       // pings near the track needed to keep following it
  uint32_t minJumpMs = 30000;     // a jump never happens faster than this
  uint32_t initMs = 6000;         // fresh start: same farthest strong cluster this long
  uint32_t lostMs = 60000;        // no echo near the track this long = fault (no value)
  uint32_t stableMs = 5000;       // "ok": echo near the track within this time ...
  float stableSpread = 2.5f;      // ... and that cluster is this tight (max-min, cm)
  float alpha = 0.3f;             // smoothing per update
  float deadband = 0.3f;          // published value moves only by more than this
};

struct Cluster {
  float med;
  float lo;
  float hi;
  uint16_t n;
};

class Tracker {
 public:
  static const int RING = 160;  // > windowMs / ping gap (20 s / 200 ms = 100)
  static const int MAXC = 12;

  Params p;

  void reset() {
    head_ = count_ = 0;
    init_ = false;
    level_ = pub_ = NAN;
    lastSupport_ = 0;
    candSince_ = 0;
    candCm_ = NAN;
    initSince_ = 0;
    initCm_ = NAN;
    lastGood_ = NAN;
    lastGoodAt_ = 0;
    lastUpdate_ = 0;
    fault_ = false;
    byTrack_ = false;
    travel_ = 0;
    farSince_ = 0;
    farCm_ = NAN;
    jumps_ = 0;
    spread_ = 0;
    nClusters_ = 0;
    validN_ = totalN_ = 0;
    supportN_ = 0;
  }

  Tracker() { reset(); }

  // One ping result. cm = NAN (or out of range) for no echo.
  void addPing(uint32_t now, float cm) {
    const bool ok = !isnan(cm) && cm >= p.minCm && cm <= p.maxCm;
    t_[head_] = now;
    v_[head_] = ok ? cm : NAN;
    head_ = (head_ + 1) % RING;
    if (count_ < RING) count_++;
  }

  // Call about once per second.
  void update(uint32_t now) {
    const uint32_t dt = lastUpdate_ ? now - lastUpdate_ : 1000;
    lastUpdate_ = now;
    buildClusters(now);

    if (!init_) {
      tryInit(now);
      return;
    }

    // 1) follow the cluster nearest to the track
    int best = -1;
    float bestD = 1e9f;
    for (int i = 0; i < nClusters_; i++) {
      const float d = fabsf(c_[i].med - level_);
      if (d <= p.trackWin && c_[i].n >= p.supportCount && d < bestD) {
        bestD = d;
        best = i;
      }
    }
    if (best >= 0) {
      supportN_ = c_[best].n;
      spread_ = c_[best].hi - c_[best].lo;
      lastSupport_ = now;
      candSince_ = 0;
      candCm_ = NAN;
      fault_ = false;
      moveTo(c_[best].med, dt, true);
      lastGood_ = level_;
      lastGoodAt_ = now;
    } else {
      supportN_ = 0;
      // 2) jump candidate: farthest strong cluster, else the strongest one
      int cand = farthestStrong();
      if (cand < 0) cand = strongest();
      if (cand >= 0) {
        const float cm = c_[cand].med;
        if (candSince_ == 0 || isnan(candCm_) || fabsf(cm - candCm_) > p.clusterGap) {
          candSince_ = now;
          candCm_ = cm;
        } else {
          candCm_ += 0.2f * (cm - candCm_);
        }
        const float dist = fabsf(candCm_ - level_);
        uint32_t need = (uint32_t)(dist / p.maxRateCmPerMin * 60000.0f);
        if (need < p.minJumpMs) need = p.minJumpMs;
        const bool persisted = now - candSince_ >= need;
        const bool oldGone = (now - lastSupport_) >= need;
        if (persisted && oldGone) {
          level_ = pub_ = candCm_;
          byTrack_ = false;  // arrived by a jump, not by following the water
          travel_ = 0;
          jumps_++;
          lastSupport_ = now;
          candSince_ = 0;
          candCm_ = NAN;
          fault_ = false;
        }
      } else {
        candSince_ = 0;
        candCm_ = NAN;
      }
      if (now - lastSupport_ > p.lostMs) {
        // Nothing trustworthy for too long: drop the value, start over.
        fault_ = true;
        init_ = false;
        level_ = pub_ = NAN;
        initSince_ = 0;
        initCm_ = NAN;
      }
    }

    // 3) a farther strong cluster that keeps coming back beats a nearer track:
    //    from the lid the water is the farthest reflector.
    if (init_ && best >= 0) {
      const int far = farthestStrong();
      if (far >= 0 && c_[far].med > level_ + p.trackWin) {
        farSeen_ = now;
        if (farSince_ == 0 || isnan(farCm_) || fabsf(c_[far].med - farCm_) > p.clusterGap) {
          farSince_ = now;
          farCm_ = c_[far].med;
        } else if (now - farSince_ >= 2 * p.minJumpMs) {
          level_ = pub_ = c_[far].med;
          byTrack_ = false;
          travel_ = 0;
          jumps_++;
          farSince_ = 0;
          farCm_ = NAN;
        }
      } else if (farSince_ && now - farSeen_ > 15000) {  // short dips in its share are OK
        farSince_ = 0;
        farCm_ = NAN;
      }
    }
  }

  bool valid() const { return init_ && !isnan(pub_); }
  bool fault() const { return fault_; }
  // Published distance (deadband applied), NAN when not valid.
  float cm() const { return valid() ? pub_ : NAN; }
  float levelRaw() const { return level_; }
  bool stable(uint32_t now) const {
    return valid() && lastSupport_ && (now - lastSupport_) <= p.stableMs && spread_ <= p.stableSpread;
  }
  // true when the current level was reached by following the water continuously
  bool byTrack() const { return byTrack_; }
  float spread() const { return spread_; }
  uint32_t jumps() const { return jumps_; }
  int clusters() const { return nClusters_; }
  const Cluster& cluster(int i) const { return c_[i]; }
  uint16_t validN() const { return validN_; }
  uint16_t totalN() const { return totalN_; }
  uint16_t supportN() const { return supportN_; }
  uint32_t lastSupport() const { return lastSupport_; }

  // Calibration helper: force the current level (after a checked calibration).
  void force(float cm, uint32_t now) {
    level_ = pub_ = cm;
    init_ = true;
    fault_ = false;
    lastSupport_ = now;
  }

 private:
  uint32_t t_[RING];
  float v_[RING];
  int head_ = 0, count_ = 0;
  bool init_ = false;
  float level_ = NAN, pub_ = NAN;
  uint32_t lastSupport_ = 0;
  uint32_t candSince_ = 0;
  float candCm_ = NAN;
  uint32_t farSince_ = 0;
  uint32_t farSeen_ = 0;
  float farCm_ = NAN;
  uint32_t initSince_ = 0;
  float initCm_ = NAN;
  float lastGood_ = NAN;
  uint32_t lastGoodAt_ = 0;
  uint32_t lastUpdate_ = 0;
  bool fault_ = false;
  bool byTrack_ = false;
  float travel_ = 0;
  uint32_t jumps_ = 0;
  float spread_ = 0;
  Cluster c_[MAXC];
  int nClusters_ = 0;
  uint16_t validN_ = 0, totalN_ = 0, supportN_ = 0;

  static void sortf(float* a, int n) {
    for (int i = 1; i < n; i++) {
      float x = a[i];
      int j = i;
      while (j > 0 && a[j - 1] > x) {
        a[j] = a[j - 1];
        j--;
      }
      a[j] = x;
    }
  }

  void buildClusters(uint32_t now) {
    float vals[RING];
    int n = 0;
    totalN_ = 0;
    for (int k = 0; k < count_; k++) {
      const int i = (head_ - 1 - k + RING) % RING;
      if (now - t_[i] > p.windowMs) break;
      totalN_++;
      if (!isnan(v_[i])) vals[n++] = v_[i];
    }
    validN_ = (uint16_t)n;
    nClusters_ = 0;
    if (!n) return;
    sortf(vals, n);
    int start = 0;
    for (int i = 1; i <= n; i++) {
      if (i == n || vals[i] - vals[i - 1] > p.clusterGap) {
        if (nClusters_ < MAXC) {
          const int len = i - start;
          Cluster& c = c_[nClusters_++];
          c.n = (uint16_t)len;
          c.lo = vals[start];
          c.hi = vals[i - 1];
          c.med = (len % 2) ? vals[start + len / 2] : 0.5f * (vals[start + len / 2 - 1] + vals[start + len / 2]);
        }
        start = i;
      }
    }
  }

  bool strong(const Cluster& c) const {
    return c.n >= p.minCount && (uint32_t)c.n * 100u >= (uint32_t)p.minSharePct * validN_;
  }

  int farthestStrong() const {
    int best = -1;
    for (int i = 0; i < nClusters_; i++) {
      if (strong(c_[i]) && (best < 0 || c_[i].med > c_[best].med)) best = i;
    }
    return best;
  }

  int strongest() const {
    int best = -1;
    for (int i = 0; i < nClusters_; i++) {
      if (strong(c_[i]) && (best < 0 || c_[i].n > c_[best].n)) best = i;
    }
    return best;
  }

  void tryInit(uint32_t now) {
    // Resume at the last good level when the water echo is back there.
    int f = -1;
    if (!isnan(lastGood_)) {
      float bd = 1e9f;
      for (int i = 0; i < nClusters_; i++) {
        const float d = fabsf(c_[i].med - lastGood_);
        if (c_[i].n >= p.minCount && d <= p.trackWin && d < bd) {
          bd = d;
          f = i;
        }
      }
    }
    const bool resume = f >= 0;
    if (!resume) f = farthestStrong();
    if (f < 0) {
      initSince_ = 0;
      initCm_ = NAN;
      return;
    }
    const float cm = c_[f].med;
    if (initSince_ == 0 || isnan(initCm_) || fabsf(cm - initCm_) > p.clusterGap) {
      initSince_ = now;
      initCm_ = cm;
      return;
    }
    initCm_ += 0.3f * (cm - initCm_);
    uint32_t need = p.initMs;
    if (!resume && !isnan(lastGood_) && now - lastGoodAt_ < 1800000u) {
      // Somewhere else than the last good level: same rule as a jump.
      const float d = fabsf(cm - lastGood_);
      uint32_t j = (uint32_t)(d / p.maxRateCmPerMin * 60000.0f);
      if (j < p.minJumpMs) j = p.minJumpMs;
      if (j > need) need = j;
    }
    if (now - initSince_ >= need) {
      init_ = true;
      level_ = pub_ = cm;
      byTrack_ = false;
      travel_ = 0;
      lastSupport_ = now;
      fault_ = false;
      spread_ = c_[f].hi - c_[f].lo;
    }
  }

  void moveTo(float target, uint32_t dt, bool tracking) {
    float step = p.alpha * (target - level_);
    const float maxStep = p.slewCmPerMin * (float)dt / 60000.0f;
    if (step > maxStep) step = maxStep;
    if (step < -maxStep) step = -maxStep;
    level_ += step;
    if (tracking) {
      travel_ += fabsf(step);
      if (travel_ >= 3.0f) byTrack_ = true;  // followed the water at least 3 cm
      if (fabsf(level_ - pub_) > p.deadband) pub_ = roundf(level_ * 10.0f) / 10.0f;
    }
  }
};

}  // namespace lf

