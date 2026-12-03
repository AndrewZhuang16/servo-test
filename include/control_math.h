#pragma once

// 调用者负责拒绝非有限数；这里只执行范围限制。
inline float clip(float x, float lo, float hi) {
  return x < lo ? lo : (x > hi ? hi : x);
}
