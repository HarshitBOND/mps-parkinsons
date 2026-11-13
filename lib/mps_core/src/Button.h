// Debounced button with short / long press events. Long press fires while still held,
// so users with tremor get feedback (haptic buzz) without needing a precise release.
#pragma once

namespace mps {

class Button {
 public:
  enum class Event { None, Short, Long };
  explicit Button(float long_s = 1.0f, float debounce_s = 0.03f) : long_s_(long_s), deb_s_(debounce_s) {}

  Event update(bool raw_pressed, float dt) {
    // debounce
    if (raw_pressed != stable_) {
      t_change_ += dt;
      if (t_change_ >= deb_s_) { stable_ = raw_pressed; t_change_ = 0; return edge(); }
    } else {
      t_change_ = 0;
    }
    if (stable_) {
      held_ += dt;
      if (!long_fired_ && held_ >= long_s_) { long_fired_ = true; return Event::Long; }
    }
    return Event::None;
  }
  bool pressed() const { return stable_; }

 private:
  Event edge() {
    if (stable_) { held_ = 0; long_fired_ = false; return Event::None; }
    // released
    Event e = (!long_fired_ && held_ >= deb_s_) ? Event::Short : Event::None;
    held_ = 0;
    return e;
  }
  float long_s_, deb_s_;
  bool stable_ = false, long_fired_ = false;
  float t_change_ = 0, held_ = 0;
};

}  // namespace mps
