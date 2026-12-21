#pragma once
// App-only preview. One copied SIL configuration per input, no devices or bus writes.
#include "app.h"
#include "cJSON.h"
struct CobraCue {
    PipelineConfig cfg{};
    unsigned long long processed=0, limited=0, changed=0, signature=14695981039346656037ULL;
    float pct[6]{}, angles[6]{}, peak=0;
    bool step(unsigned rate, bool reset, const float* axes) {
        if (reset || !processed) {
            if (cfg.input_filter.enabled) {
                inputFilterUpdateSampleRate(&cfg.input_filter,float(rate));
                resetInputFilter(&cfg.input_filter);
            }
            if (cfg.mca.enabled) {
                mcaUpdateSampleRate(&cfg.mca,float(rate));
                resetMotionCueing(&cfg.mca);
            }
        }
        float filtered[6], raw[6], pose[6];
        if (cfg.input_filter.enabled) processInputFilter(&cfg.input_filter, axes, filtered);
        else memcpy(filtered,axes,sizeof(filtered));
        processMotionCueing(&cfg.mca,filtered,raw);
        bool different=false;
        for(int i=0;i<6;++i){
            different |= std::fabs(raw[i]-filtered[i])>1e-4f;
            pct[i]=raw[i]*(cfg.intensity/100.f)*(cfg.axis_gain[i]/100.f)*(cfg.axis_invert[i]?-1.f:1.f);
            pose[i]=pct[i]*.01f*cfg.axis_scales.scale[i];
            if(cfg.axis_scales.is_angle[i])pose[i]*=0.017453292519943295f;
            if(!std::isfinite(pose[i]))return false;
            peak=(std::max)(peak,std::fabs(pct[i]));
        }
        // Match the entity pipeline's longitudinal/lateral to IK coordinate swap.
        std::swap(pose[0],pose[1]);
        calcAllActuatorAngles(pose,&cfg.platform,angles);
        if(validatePositionV2(pose,&cfg.platform))++limited;
        for(float angle:angles)if(!std::isfinite(angle))return false;
        // Order-sensitive comparison of all six cues and predicted servo angles.
        for(const auto* values:{pct,angles})
            for(size_t j=0;j<sizeof(pct);++j)
                signature=(signature^reinterpret_cast<const unsigned char*>(values)[j])*1099511628211ULL;
        ++processed;
        if(different)++changed;
        return true;
    }
};
const char* StartCobraPreview(int entity);
void StopCobraPreview();
void DrawCobraPreview();
cJSON* CobraReport();
extern bool ShowCobraPreview;
