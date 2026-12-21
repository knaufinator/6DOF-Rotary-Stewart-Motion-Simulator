#include "cobra_monitor.h"
#include "imgui.h"

bool ShowCobraPreview=false;

void DrawCobraPreview(){
    static bool wasOpen=false;
    if(g_app.motion_started||g_app.plugin_mgr.activeIndex()>=0||(wasOpen&&!ShowCobraPreview))
        StopCobraPreview();
    wasOpen=ShowCobraPreview;
    if(!ShowCobraPreview)return;
    static int entity=-1;
    static const char* error=nullptr;
    ImGui::SetNextWindowSize(ImVec2(580,426),ImGuiCond_FirstUseEver);
    if(ImGui::Begin("Cobra telemetry",&ShowCobraPreview)){
        auto* root=CobraReport();
        auto get=[](cJSON* obj,const char* key){return cJSON_GetObjectItemCaseSensitive(obj,key);};
        auto value=[&](cJSON* obj,const char* key){return cJSON_GetNumberValue(get(obj,key));};
        bool active=cJSON_IsTrue(get(root,"monitor_running"));
        const char* selected="First enabled SIL";
        for(const auto& e:g_app.entities)if(e.id==entity)selected=e.name;
        ImGui::TextColored(ImVec4(.46f,.85f,.71f,1.f),"SOFTWARE PREVIEW   /   NO DEVICE OUTPUT");
        ImGui::TextWrapped("Copies the selected profile at start. Stop and restart to use changed settings.");
        ImGui::BeginDisabled(active);
        ImGui::SetNextItemWidth(245.f);
        if(ImGui::BeginCombo("##sil",selected)){
            if(ImGui::Selectable("First enabled SIL",entity==-1))entity=-1;
            for(const auto& e:g_app.entities){
                if(!e.enabled||e.type!=EntityType::SIL)continue;
                ImGui::PushID(e.id);
                if(ImGui::Selectable(e.name,e.id==entity))entity=e.id;
                ImGui::PopID();
            }
            ImGui::EndCombo();
        }
        ImGui::EndDisabled();
        ImGui::SameLine();
        if(ImGui::Button(active?"Stop preview":"Start preview")){
            if(active){StopCobraPreview();error=nullptr;}
            else error=StartCobraPreview(entity);
        }
        if(error)ImGui::TextWrapped("%s",error);
        if(active){
            ImGui::Text("%s   /   Dynamics %s   /   UDP %s",get(root,"profile")->valuestring,
                  cJSON_IsTrue(get(root,"mca_enabled"))?"on":"off",
                  cJSON_IsTrue(get(root,"udp_bound"))?"ready":"unavailable");
        }
        for(const auto* stream:{"memory","udp"}){
            auto* data=get(root,stream);
            bool fresh=cJSON_IsTrue(get(data,"fresh"));
            ImGui::Separator();
            ImGui::Text("%s   /   %s   /   %.0f Hz   /   %.0f samples",
                *stream=='m'?"Shared memory":"UDP 47727",fresh?"Live":active?"Waiting":"Stopped",
                value(data,"rate_hz"),value(data,"processed"));
            ImGui::Text("Mean %.2f ms   Peak %.2f ms   Missing %.0f   Rejected %.0f",
                value(data,"mean_ms"),value(data,"max_ms"),value(data,"missing"),
                value(data,"invalid")+value(data,"reordered"));
            ImGui::Text("P99 %.0f us   >= 1 ms %.0f   Event wakes %.0f",
                value(data,"p99_us"),value(data,"at_least_1ms"),value(data,"event_batches"));
            ImGui::Text("Outside workspace %.0f   Peak cue %.1f%%",value(data,"limited"),value(data,"peak_pct"));
            const char* labels[]={"Surge","Sway","Heave","Roll","Pitch","Yaw"};
            if(ImGui::BeginTable(stream,6,ImGuiTableFlags_SizingStretchSame)){
                for(int i=0;i<6;++i){
                    ImGui::TableNextColumn();
                    ImGui::TextUnformatted(labels[i]);
                    if(fresh)ImGui::Text("%+.1f%%",cJSON_GetArrayItem(get(data,"last_cue"),i)->valuedouble);
                    else ImGui::TextDisabled("--");
                }
                ImGui::EndTable();
            }
        }
        cJSON_Delete(root);
    }
    ImGui::End();
    if(!ShowCobraPreview)StopCobraPreview();
}
