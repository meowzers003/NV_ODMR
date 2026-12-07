typedef struct stat {
  uint32_t n = 0;
  double mean = 0.0;
  double m2 = 0.0;
  void add(double v) {
    ++n;
    double d = v - mean;
    mean += d / static_cast<double>(n);
    m2 += d * (v - mean);
  }
  double sd() const { return n > 1 ? sqrt(m2 / (n - 1)) : NAN; }
  double sem() const { return n > 1 ? sd() / sqrt(static_cast<double>(n)) : NAN; }
} Stat;

typedef struct result {
  Stat x, y, off, on;
  bool timingOK = true;
  bool locked = true;
} Result;
