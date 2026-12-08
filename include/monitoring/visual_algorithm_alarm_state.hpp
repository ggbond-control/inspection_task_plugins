#pragma once

#include <cstdint>

namespace inspection_task_hub {

// Owned by one algorithm request; discard together with its session.
struct VisualAlgorithmAlarmState {
  bool accept(uint32_t sequence, bool streaming, int exception) {
    // Invalid results cannot rearm an alarm. Older results cannot undo newer state.
    if (exception != 0 && exception != 1) return false;
    if (has_sequence && sequence <= last_sequence) return false;
    has_sequence = true;
    last_sequence = sequence;
    if (exception == 0) {
      if (streaming && ++normal_count >= 3) latched = false;
      if (normal_count > 3) normal_count = 3;
      return false;
    }
    normal_count = 0;
    if (latched) return false;
    latched = true;
    return true;
  }

  bool has_sequence = false;
  uint32_t last_sequence = 0;
  unsigned normal_count = 0;
  bool latched = false;
};

}  // namespace inspection_task_hub
