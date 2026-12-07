// Self-contained accumulators (no external LockInTypes.h needed).
struct RunningStats {
  uint32_t n = 0;
  double mean = 0, m2 = 0;
  void add(double value) {
    ++n;
    const double delta = value - mean;
    mean += delta / n;
    m2 += delta * (value - mean);
  }
  double sem() const { return n > 1 ? sqrt(m2 / (n - 1) / n) : 0.0; }
};
struct Result {
  RunningStats x, y, on, off;
  bool timingOK = true;
  bool locked = true;
};