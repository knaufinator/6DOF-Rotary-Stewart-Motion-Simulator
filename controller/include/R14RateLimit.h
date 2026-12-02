#pragma once
#include <cstdint>
#include "R14PoseStage.h"
namespace r14 {
// Working maximum of the pose-stage count rate (COM:RATEMAX), pulses/s. PoseTune::kRateCeiling
// is the compile-time hard limit and stays the bound of everything here; the working maximum
// is the bound a COM:TUNE rate is taken against, changed between runs only and kept in the
// settings store of the firmware (NVS namespace "stewart", as tick_us and input_src are): one
// boot value and kSlots presets. Integers only. Pure logic, shared with the host tests; the
// store is two calls the caller gives (null or failing: nothing is kept, the value still works).
struct RateLimit {
    static constexpr int kSlots=4;                 // presets 1..kSlots; slot 0 is the boot value
    using Get=bool(*)(const char* key,int32_t* value);
    using Set=bool(*)(const char* key,int32_t value);
    int32_t cur=PoseTune::kRateCeiling;            // with nothing saved the hard limit is the bound, as before
    int32_t saved[kSlots+1]={-1,-1,-1,-1,-1};      // what the store holds; -1 = nothing (or not a rate)
    static bool in_range(int32_t v){return v>=PoseTune::kRateMin && v<=PoseTune::kRateCeiling;}
    static const char* key(int slot) {
        static const char* const k[kSlots+1]={"pose_rmax","pose_rmax1","pose_rmax2","pose_rmax3","pose_rmax4"};
        return slot>=0 && slot<=kSlots?k[slot]:nullptr;
    }
    // Boot: read the store once (no flash read later, a run may be under way). A boot value
    // out of range is ignored, never clamped: a hard limit lowered by a later build does not
    // turn an old saved figure into its new maximum silently.
    void load(Get get) {
        for(int i=0;i<=kSlots;++i) {
            int32_t v=0;
            saved[i]=get && get(key(i),&v) && in_range(v)?v:-1;
        }
        if(saved[0]>=0)cur=saved[0];
    }
    bool set(int32_t v){if(!in_range(v))return false;cur=v;return true;}
    // The working value to the boot value (slot 0) or a preset.
    bool save(int slot,Set set_value) {
        if(!key(slot) || !set_value || !set_value(key(slot),cur))return false;
        saved[slot]=cur;return true;
    }
    // A saved value becomes the working one.
    bool recall(int slot){return key(slot) && saved[slot]>=0 && set(saved[slot]);}
    // A tune rate as it stands under the working maximum.
    int32_t bound(int32_t rate) const {return rate>cur?cur:rate;}
};
}
