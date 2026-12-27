// Preset mapping for the drive screen's three height keys (pure, host-testable).
// Profile 0 belongs to the manifold's internal air-out path and profile 4 is spare, so this UI
// only ever selects and saves profiles 1, 2 and 3.
#pragma once

namespace drive
{

static constexpr int kPresetLow = 1;
static constexpr int kPresetMed = 2;
static constexpr int kPresetHigh = 3;

// On-screen key order (top to bottom): High, Medium, Low.
enum KeySlot : int
{
    KEY_HIGH = 0,
    KEY_MED = 1,
    KEY_LOW = 2,
};

static constexpr int kKeyPreset[3] = {kPresetHigh, kPresetMed, kPresetLow};

// True only for the three profiles this UI owns; 0 (air out) and 4 (spare) are never UI targets.
static inline bool presetIsKey(int profileIndex)
{
    return profileIndex >= kPresetLow && profileIndex <= kPresetHigh;
}

} // namespace drive
