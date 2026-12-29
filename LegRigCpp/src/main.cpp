#include "controller.hpp"
#include "viewport.hpp"
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <implot.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl2.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>

namespace {
using namespace leg;
const char* joints[]={"Hip abduction","Hip flexion","Knee"};
const char* patterns[]={"Manual","Step cycle","Circle (sagittal)","Squat","Side sway"};
double now() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
bool edit(const char* label,double& value,float speed=1) {
    float v=float(value); bool changed=ImGui::DragFloat(label,&v,speed,0,0,"%.3f");
    if(changed) value=v; return changed;
}
void panel(const char* name,float x,float y,float width,float height) {
    ImGui::SetNextWindowPos(ImVec2(x,y),ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(std::max(width,50.f),std::max(height,50.f)),ImGuiCond_Always);
    ImGui::Begin(name,nullptr,ImGuiWindowFlags_NoMove|ImGuiWindowFlags_NoResize|ImGuiWindowFlags_NoCollapse);
}
struct History {
    std::deque<double> time;
    std::array<std::deque<double>,3> torque,angle;
    void add(const Snapshot& s,double origin) {
        time.push_back(s.sample_time-origin);
        for(int i=0;i<3;++i) { torque[i].push_back(s.motors[i].torque); angle[i].push_back(degrees(s.measured_q[i])); }
        if(time.size()>600) { time.pop_front(); for(int i=0;i<3;++i) { torque[i].pop_front();angle[i].pop_front(); } }
    }
    void plot(const char* label,bool angles,float height) {
        if(ImPlot::BeginPlot(label,ImVec2(-1,std::max(height,80.f)))) {
            ImPlot::SetupAxes("Time (s)",angles?"Joint (deg)":"Commanded torque (Nm)");
            if(!time.empty()) ImPlot::SetupAxisLimits(ImAxis_X1,std::max(0.0,time.back()-10),std::max(10.0,time.back()),ImGuiCond_Always);
            ImPlot::SetupAxis(ImAxis_Y1,nullptr,ImPlotAxisFlags_AutoFit);
            std::vector<double> x(time.begin(),time.end());
            for(int i=0;i<3;++i) {
                const auto& source=angles?angle[i]:torque[i];
                std::vector<double> y(source.begin(),source.end());
                if(!x.empty()) ImPlot::PlotLine(joints[i],x.data(),y.data(),int(x.size()));
            }
            ImPlot::EndPlot();
        }
    }
};
int application(int argc,char** argv) {
    int smoke=0; std::string path="leg_config.json",screenshot;
    for(int i=1;i<argc;++i) {
        std::string arg=argv[i];
        if(arg=="--smoke-frames" && i+1<argc) smoke=std::stoi(argv[++i]);
        else if(arg=="--config" && i+1<argc) path=argv[++i];
        else if(arg=="--screenshot" && i+1<argc) screenshot=argv[++i];
        else throw std::runtime_error("Usage: LegRigCpp [--config FILE] [--smoke-frames N [--screenshot FILE.ppm]]");
    }
    Config cfg;
    if(std::filesystem::exists(std::filesystem::u8path(path))) cfg=load_config(path);
    if(smoke<0) throw std::runtime_error("Invalid smoke frame count.");
    if(!screenshot.empty()&&!smoke) throw std::runtime_error("--screenshot requires --smoke-frames.");
    glfwSetErrorCallback([](int code,const char* text){std::cerr<<"GLFW "<<code<<": "<<text<<'\n';});
    if(!glfwInit()) throw std::runtime_error("GLFW initialization failed.");
    struct GlfwCleanup { ~GlfwCleanup(){glfwTerminate();} } glfwCleanup;
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR,2);glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR,1);
    if(smoke) glfwWindowHint(GLFW_VISIBLE,GLFW_FALSE);
    GLFWwindow* window=glfwCreateWindow(1540,960,"Piccolo Leg Rig - C++ / Dear ImGui",nullptr,nullptr);
    if(!window) throw std::runtime_error("Cannot create the OpenGL window.");
    struct WindowCleanup { GLFWwindow* p; ~WindowCleanup(){glfwDestroyWindow(p);} } windowCleanup{window};
    glfwMakeContextCurrent(window);glfwSwapInterval(smoke?0:1);
    IMGUI_CHECKVERSION();ImGui::CreateContext();ImPlot::CreateContext();
    struct UiCleanup { ~UiCleanup(){ImPlot::DestroyContext();ImGui::DestroyContext();} } uiCleanup;
    auto& io=ImGui::GetIO();io.ConfigFlags|=ImGuiConfigFlags_NavEnableKeyboard;io.IniFilename=nullptr;
    ImGui::StyleColorsDark();
    auto& style=ImGui::GetStyle();style.WindowRounding=5;style.FrameRounding=4;style.FramePadding=ImVec2(6,5);
    style.Colors[ImGuiCol_WindowBg]=ImVec4(.07f,.085f,.11f,1);
    style.Colors[ImGuiCol_Header]=ImVec4(.1f,.29f,.42f,1);
    if(!ImGui_ImplGlfw_InitForOpenGL(window,true)) throw std::runtime_error("ImGui GLFW backend failed.");
    if(!ImGui_ImplOpenGL2_Init()) { ImGui_ImplGlfw_Shutdown();throw std::runtime_error("ImGui OpenGL backend failed."); }
    struct BackendCleanup { ~BackendCleanup(){ImGui_ImplOpenGL2_Shutdown();ImGui_ImplGlfw_Shutdown();} } backendCleanup;
    Viewport viewport;
    Controller controller(cfg);
    Input input;input.config=cfg;input.target=cfg.home();input.manual_q=inverse(input.target,cfg.geometry).q;
    if(smoke) { input.pattern_running=true;input.pattern_kind=2;controller.set_input(input);controller.request(Action::Stream); }
    else controller.request(Action::RefreshPorts);
    char port[128]{},configPath[1024]{};
    std::snprintf(port,sizeof(port),"%s",cfg.port.c_str());std::snprintf(configPath,sizeof(configPath),"%s",path.c_str());
    bool workspace=false,ghost=true;
    std::string uiError;
    uint64_t mappingRevision=0,stopRevision=0;
    History history;
    double origin=now(),lastSample=0;
    int frames=0;
    while(!glfwWindowShouldClose(window) && (!smoke || frames<smoke)) {
        glfwPollEvents();
        ImGui_ImplOpenGL2_NewFrame();ImGui_ImplGlfw_NewFrame();ImGui::NewFrame();
        auto s=controller.snapshot();
        if(s.stop_revision!=stopRevision) {stopRevision=s.stop_revision;input.pattern_running=false;}
        if(s.mapping_revision!=mappingRevision) { mappingRevision=s.mapping_revision;input.config=s.captured_config; }
        auto action=[&](Action a){try {controller.request(a);uiError.clear();} catch(const std::exception& e){uiError=e.what();}};
        auto stop=[&]{input.pattern_running=false;controller.stop();};
        if(ImGui::IsKeyPressed(ImGuiKey_Escape,false)) stop();
        if(s.sample_time!=lastSample && s.sample_time>0) {lastSample=s.sample_time;history.add(s,origin);}
        float width=io.DisplaySize.x,height=io.DisplaySize.y,left=std::min(460.f,width*.4f),top=100;
        panel("Connection / safety",0,0,width,top);
        ImGui::SetNextItemWidth(125);ImGui::InputText("Port",port,sizeof(port));
        ImGui::SameLine();ImGui::SetNextItemWidth(110);
        if(ImGui::BeginCombo("##ports","Select")) {
            for(const auto& name:s.ports) if(ImGui::Selectable(name.c_str())) std::snprintf(port,sizeof(port),"%s",name.c_str());
            ImGui::EndCombo();
        }
        ImGui::SameLine();
        ImGui::BeginDisabled(s.busy||s.streaming||s.armed);
        if(ImGui::Button("Refresh")) action(Action::RefreshPorts);
        ImGui::SameLine();
        if(ImGui::Button(s.connected?"Disconnect":"Connect")) {
            input.config.port=port; controller.set_input(input);
            action(s.connected?Action::Disconnect:Action::Connect);
        }
        ImGui::EndDisabled();
        ImGui::SameLine();ImGui::BeginDisabled(s.busy||s.streaming||s.armed);
        if(ImGui::Button("ARM + STREAM")) {controller.set_input(input);action(Action::Arm);}
        ImGui::SameLine();if(ImGui::Button("Stream (no arm)")) {controller.set_input(input);action(Action::Stream);}
        ImGui::EndDisabled();ImGui::SameLine();
        ImGui::PushStyleColor(ImGuiCol_Button,ImVec4(.65f,.08f,.1f,1));
        if(ImGui::Button("STOP / DISARM [Esc]")) stop();ImGui::PopStyleColor();
        ImGui::TextColored(s.armed?ImVec4(1,.35f,.2f,1):ImVec4(.35f,.85f,.6f,1),"%s | %s%s | %.1f FPS | stream %.1f Hz | cycle %.2f ms | overruns %llu",
            s.connected?(s.bridge?"USB-CAN v2":"Direct USB"):"SIMULATION",
            s.armed?"ARMED":"NOT ARMED",s.busy?" | working...":"",double(io.Framerate),s.actual_hz,s.cycle_ms,
            static_cast<unsigned long long>(s.missed_deadlines));
        if(!uiError.empty()||!s.error.empty()) ImGui::TextColored(ImVec4(1,.4f,.35f,1),"%s",(!uiError.empty()?uiError:s.error).c_str());
        ImGui::End();

        panel("Rig controls",0,top,left,height-top);
        if(ImGui::BeginTabBar("Controls")) {
            if(ImGui::BeginTabItem("Target")) {
                if(ImGui::Button("Home pose")) {input.target=input.config.home();input.joint_mode=false;++input.revision;}
                ImGui::SameLine();ImGui::BeginDisabled(!s.connected||s.busy||s.armed||s.streaming);
                if(ImGui::Button("Use measured pose")) action(Action::SyncPose);
                ImGui::EndDisabled();
                ImGui::TextWrapped("x forward, y left, z up. Drag the 3D view to orbit; wheel to zoom.");
                Vec target=s.target;
                bool changed=false;changed|=edit("Foot X (mm)",target[0]);changed|=edit("Foot Y (mm)",target[1]);changed|=edit("Foot Z (mm)",target[2]);
                if(changed) {input.target=target;input.joint_mode=false;++input.revision;}
                ImGui::SeparatorText("Joint angles");
                for(int i=0;i<3;++i) {
                    float angle=float(degrees(s.q[i]));
                    if(ImGui::SliderFloat(joints[i],&angle,float(input.config.actuators[i].min_deg),float(input.config.actuators[i].max_deg),"%.1f deg")) {
                        input.manual_q=s.q;input.manual_q[i]=radians(angle);input.joint_mode=true;++input.revision;
                    }
                }
                ImGui::TextColored(s.reachable?ImVec4(.4f,1,.6f,1):ImVec4(1,.5f,.2f,1),s.reachable?"Reachable":"Target clamped to workspace / joint limits");
                ImGui::SeparatorText("Trajectory");
                ImGui::Combo("Pattern",&input.pattern_kind,patterns,5);
                edit("Period (s)",input.period,.01f);input.period=std::clamp(input.period,.2,20.0);
                edit("Amplitude (mm)",input.amplitude,.5f);edit("Foot lift (mm)",input.lift,.5f);
                ImGui::Checkbox("Run pattern",&input.pattern_running);
                ImGui::Checkbox("Gamepad (Windows XInput)",&input.gamepad);
                edit("Gamepad speed (mm/s)",input.gamepad_speed,1);
                ImGui::Text("Gamepad: %s",s.gamepad_connected?"connected":"not connected / disabled");
                ImGui::TextWrapped("Left stick: X/Y. Triggers: up/down. Y: home. B: STOP.");
                ImGui::Checkbox("Measured / simulated ghost",&ghost);
                ImGui::Checkbox("Workspace point cloud",&workspace);
                ImGui::EndTabItem();
            }
            if(ImGui::BeginTabItem("Rig")) {
                ImGui::BeginDisabled(s.armed||s.streaming||s.busy);
                edit("Hip offset (mm)",input.config.geometry.hip_offset);
                edit("Thigh (mm)",input.config.geometry.thigh);edit("Shank (mm)",input.config.geometry.shank);
                ImGui::Checkbox("Knee bends backwards",&input.config.geometry.knee_backward);
                ImGui::Checkbox("Knee motor at hip (coupled)",&input.config.knee_motor_at_hip);
                edit("Motor diameter (mm)",input.config.motor_diameter);
                edit("Motor height (mm)",input.config.motor_height);edit("Peak torque (Nm)",input.config.motor_peak_torque,.05f);
                ImGui::InputInt("Baud (CDC ignores baud)",&input.config.baud);
                ImGui::EndDisabled();
                edit("Vertical foot load (N)",input.config.control.foot_load_n,.1f);
                auto tau=actuator_torques(s.q,input.config);
                ImGui::SeparatorText("Static actuator torque estimate");
                for(int i=0;i<3;++i) ImGui::Text("%s: %.3f Nm / %.2f Nm peak",joints[i],tau[i],input.config.motor_peak_torque);
                ImGui::SeparatorText("Compatible JSON configuration");
                ImGui::InputText("File",configPath,sizeof(configPath));
                ImGui::BeginDisabled(s.armed||s.streaming||s.busy);
                if(ImGui::Button("Load / import Python config")) {
                    try {
                        auto loaded=load_config(configPath);input.config=loaded;input.target=loaded.home();input.joint_mode=false;++input.revision;
                        std::snprintf(port,sizeof(port),"%s",loaded.port.c_str());uiError.clear();
                    } catch(const std::exception& e) {uiError=e.what();}
                }
                ImGui::EndDisabled();
                if(ImGui::Button("Save configuration")) {
                    try {input.config.port=port;save_config(configPath,input.config);uiError.clear();}
                    catch(const std::exception& e) {uiError=e.what();}
                }
                ImGui::EndTabItem();
            }
            if(ImGui::BeginTabItem("Motors")) {
                ImGui::BeginDisabled(s.armed||s.streaming||s.busy);
                for(int i=0;i<3;++i) {
                    ImGui::PushID(i);auto& a=input.config.actuators[i];
                    ImGui::SeparatorText(joints[i]);
                    ImGui::InputInt("Node address",&a.address);ImGui::InputInt("Direction (+1/-1)",&a.direction);
                    edit("Gear ratio",a.gear_ratio,.1f);edit("Reference (deg)",a.reference_deg,.1f);
                    ImGui::InputInt("Zero counts",&a.zero_counts);
                    edit("Min joint (deg)",a.min_deg,.5f);edit("Max joint (deg)",a.max_deg,.5f);
                    ImGui::PopID();
                }
                ImGui::BeginDisabled(!s.connected);
                if(ImGui::Button("Capture encoder zero at commanded pose")) action(Action::CaptureZero);
                ImGui::EndDisabled();ImGui::EndDisabled();
                ImGui::TextWrapped("Capture zero changes host mapping only. Save JSON afterwards. It does not reset the firmware encoder origin.");
                ImGui::EndTabItem();
            }
            if(ImGui::BeginTabItem("Control")) {
                ImGui::BeginDisabled(s.armed||s.streaming||s.busy);
                ImGui::Checkbox("Compact CAN (generic bridge v2)",&input.config.control.compact_can);
                ImGui::EndDisabled();
                edit("Stream rate (Hz)",input.config.control.stream_rate_hz,1);
                edit("Kp (Nm/rad)",input.config.control.kp_nm_per_rad,.1f);
                edit("Kd (Nm s/rad)",input.config.control.kd_nm_s_per_rad,.01f);
                edit("Torque limit (Nm)",input.config.control.torque_limit_nm,.05f);
                ImGui::InputInt("Watchdog (ms)",&input.config.control.watchdog_ms,10);
                ImGui::TextWrapped("Gains apply live while streaming. Keep motor watchdogs enabled. Compact targets use the absolute centered output turn, not host-relative wrap.");
                ImGui::SeparatorText("Timing");
                ImGui::Text("Last I/O cycle: %.3f ms",s.cycle_ms);
                ImGui::Text("Last worker iteration: %.3f ms",s.worker_ms);
                ImGui::Text("Sample age: %.1f ms",s.sample_time?1000*(now()-s.sample_time):0);
                ImGui::TextWrapped("Rendering, input processing and serial I/O do not share the UI thread. Windows is not a hard real-time controller.");
                ImGui::EndTabItem();
            }
            if(ImGui::BeginTabItem("Log")) {
                for(const auto& line:s.messages) ImGui::TextWrapped("%s",line.c_str());
                ImGui::EndTabItem();
            }
            ImGui::EndTabBar();
        }
        ImGui::End();
        float viewHeight=std::max(150.f,(height-top)*.60f);
        panel("3D leg / commanded target",left,top,width-left,viewHeight);
        viewport.draw(input.config,s.q,s.measured_q,s.target,s.centre,ghost,s.reachable,workspace,input.pattern_kind,input.period,input.amplitude,input.lift);
        ImGui::End();
        panel("Feedback",left,top+viewHeight,width-left,height-top-viewHeight);
        if(ImGui::BeginTable("Motor feedback",5,ImGuiTableFlags_Borders|ImGuiTableFlags_RowBg)) {
            for(const char* title:{"Joint","Target deg","Encoder deg","Cmd torque Nm","Status"}) ImGui::TableSetupColumn(title);
            ImGui::TableHeadersRow();
            for(int i=0;i<3;++i) {
                ImGui::TableNextRow();ImGui::TableNextColumn();ImGui::TextUnformatted(joints[i]);
                ImGui::TableNextColumn();ImGui::Text("%.2f",degrees(s.q[i]));
                ImGui::TableNextColumn();
                if(s.feedback_time[i]>0) ImGui::Text("%.2f",degrees(s.measured_q[i]));else ImGui::TextUnformatted("--");
                ImGui::TableNextColumn();
                if(s.feedback_time[i]>0) ImGui::Text("%.3f",s.motors[i].torque);else ImGui::TextUnformatted("--");
                ImGui::TableNextColumn();
                if(s.feedback_time[i]>0) ImGui::Text("%d (%.0f ms)",s.motors[i].status,1000*(now()-s.feedback_time[i]));
                else ImGui::TextUnformatted("No sample");
            }
            ImGui::EndTable();
        }
        float plotHeight=ImGui::GetContentRegionAvail().y;
        if(ImGui::BeginTabBar("Plots")) {
            if(ImGui::BeginTabItem("Commanded torque")) {history.plot("Torque history",false,plotHeight-30);ImGui::EndTabItem();}
            if(ImGui::BeginTabItem("Encoder joints")) {history.plot("Joint history",true,plotHeight-30);ImGui::EndTabItem();}
            ImGui::EndTabBar();
        }
        ImGui::End();
        controller.set_input(input);
        ImGui::Render();int fbw=0,fbh=0;glfwGetFramebufferSize(window,&fbw,&fbh);
        glViewport(0,0,fbw,fbh);glClearColor(.04f,.05f,.06f,1);glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL2_RenderDrawData(ImGui::GetDrawData());
        if(!screenshot.empty() && frames==smoke-1) {
            std::vector<uint8_t> rgb(size_t(fbw)*fbh*3);
            glPixelStorei(GL_PACK_ALIGNMENT,1);glReadBuffer(GL_BACK);
            glReadPixels(0,0,fbw,fbh,GL_RGB,GL_UNSIGNED_BYTE,rgb.data());
            std::ofstream file(std::filesystem::u8path(screenshot),std::ios::binary);
            file.exceptions(std::ios::badbit|std::ios::failbit);
            file<<"P6\n"<<fbw<<' '<<fbh<<"\n255\n";
            for(int y=fbh-1;y>=0;--y) file.write(reinterpret_cast<const char*>(rgb.data()+size_t(y)*fbw*3),std::streamsize(fbw)*3);
            file.close();
        }
        if(smoke && glGetError()!=GL_NO_ERROR) throw std::runtime_error("OpenGL error during smoke test.");
        glfwSwapBuffers(window);++frames;
    }
    controller.stop();
    if(smoke) {
        auto s=controller.snapshot();
        if(s.connected) throw std::runtime_error("Smoke test must never connect hardware.");
        if(s.sample_time==0||!s.error.empty()) throw std::runtime_error("Simulation worker failed during smoke test: "+s.error);
        std::cout<<"Rendered "<<frames<<" ImGui/OpenGL frames in simulation; no hardware connection.\n";
    }
    return 0;
}
}
int main(int argc,char** argv) {
    try {return application(argc,argv);}
    catch(const std::exception& e) {std::cerr<<"LegRigCpp: "<<e.what()<<'\n';return 1;}
}
