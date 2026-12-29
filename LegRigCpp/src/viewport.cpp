#include "viewport.hpp"
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace leg {
namespace {
constexpr GLenum framebuffer=0x8D40,renderbuffer=0x8D41,color_attachment=0x8CE0,depth_attachment=0x8D00;
constexpr GLenum depth24=0x81A6,complete=0x8CD5;
#ifdef _WIN32
#define GL_CALL __stdcall
#else
#define GL_CALL
#endif
template<typename T> T proc(const char* name) {
    auto p=glfwGetProcAddress(name);
    if(!p) throw std::runtime_error(std::string("OpenGL framebuffer function unavailable: ")+name);
    return reinterpret_cast<T>(p);
}
Vec cross(Vec a,Vec b) { return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]}; }
Vec unit(Vec a) { return scale(a,1/std::max(norm(a),1e-12)); }
void vertex(Vec a) { glVertex3dv(a.data()); }
}
struct Viewport::Impl {
    using Gen=void(GL_CALL*)(GLsizei,GLuint*);
    using Bind=void(GL_CALL*)(GLenum,GLuint);
    using Delete=void(GL_CALL*)(GLsizei,const GLuint*);
    using Tex=void(GL_CALL*)(GLenum,GLenum,GLenum,GLuint,GLint);
    using Storage=void(GL_CALL*)(GLenum,GLenum,GLsizei,GLsizei);
    using Attach=void(GL_CALL*)(GLenum,GLenum,GLenum,GLuint);
    using Check=GLenum(GL_CALL*)(GLenum);
    Gen gen_fbo=proc<Gen>("glGenFramebuffers"),gen_rbo=proc<Gen>("glGenRenderbuffers");
    Bind bind_fbo=proc<Bind>("glBindFramebuffer"),bind_rbo=proc<Bind>("glBindRenderbuffer");
    Delete delete_fbo=proc<Delete>("glDeleteFramebuffers"),delete_rbo=proc<Delete>("glDeleteRenderbuffers");
    Tex attach_tex=proc<Tex>("glFramebufferTexture2D");
    Storage storage=proc<Storage>("glRenderbufferStorage");
    Attach attach_depth=proc<Attach>("glFramebufferRenderbuffer");
    Check check=proc<Check>("glCheckFramebufferStatus");
    GLuint fbo=0,texture=0,depth=0,cylinder=0;
    int width=0,height=0;
    double yaw=45,pitch=25,distance=650;
    Impl() {
        gen_fbo(1,&fbo); gen_rbo(1,&depth); glGenTextures(1,&texture);
        cylinder=glGenLists(1);
        glNewList(cylinder,GL_COMPILE);
        constexpr int segments=20;
        glBegin(GL_QUADS);
        for(int i=0;i<segments;++i) {
            double a=2*pi*i/segments,b=2*pi*(i+1)/segments;
            glNormal3d(std::cos(a),std::sin(a),0); glVertex3d(std::cos(a),std::sin(a),0); glVertex3d(std::cos(a),std::sin(a),1);
            glNormal3d(std::cos(b),std::sin(b),0); glVertex3d(std::cos(b),std::sin(b),1); glVertex3d(std::cos(b),std::sin(b),0);
        }
        glEnd();
        for(int cap=0;cap<2;++cap) {
            glBegin(GL_TRIANGLE_FAN); glNormal3d(0,0,cap?1:-1); glVertex3d(0,0,cap);
            for(int i=0;i<=segments;++i) { double a=2*pi*(cap?i:-i)/segments; glVertex3d(std::cos(a),std::sin(a),cap); }
            glEnd();
        }
        glEndList();
    }
    ~Impl() { glDeleteLists(cylinder,1); glDeleteTextures(1,&texture); delete_rbo(1,&depth); delete_fbo(1,&fbo); }
    void resize(int w,int h) {
        if(w==width&&h==height) return;
        width=w;height=h;
        glBindTexture(GL_TEXTURE_2D,texture);
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
        glTexImage2D(GL_TEXTURE_2D,0,GL_RGBA,w,h,0,GL_RGBA,GL_UNSIGNED_BYTE,nullptr);
        bind_fbo(framebuffer,fbo); attach_tex(framebuffer,color_attachment,GL_TEXTURE_2D,texture,0);
        bind_rbo(renderbuffer,depth); storage(renderbuffer,depth24,w,h);
        attach_depth(framebuffer,depth_attachment,renderbuffer,depth);
        if(check(framebuffer)!=complete) throw std::runtime_error("OpenGL 3D framebuffer is incomplete.");
        bind_fbo(framebuffer,0);
    }
    void rod(Vec a,Vec b,double radius) {
        Vec z=subtract(b,a); double length=norm(z); if(length<1e-8) return;
        z=unit(z); Vec x=unit(cross(std::abs(z[2])<.9?Vec{0,0,1}:Vec{0,1,0},z)),y=cross(z,x);
        double matrix[]={x[0],x[1],x[2],0,y[0],y[1],y[2],0,z[0],z[1],z[2],0,a[0],a[1],a[2],1};
        glPushMatrix(); glMultMatrixd(matrix); glScaled(radius,radius,length); glCallList(cylinder); glPopMatrix();
    }
    void camera() {
        double a=radians(yaw),b=radians(pitch);
        Vec target{0,0,-130},eye=add(target,{distance*std::cos(b)*std::cos(a),distance*std::cos(b)*std::sin(a),distance*std::sin(b)});
        Vec f=unit(subtract(target,eye)),s=unit(cross(f,{0,0,1})),u=cross(s,f);
        double matrix[]={s[0],u[0],-f[0],0,s[1],u[1],-f[1],0,s[2],u[2],-f[2],0,0,0,0,1};
        glMultMatrixd(matrix); glTranslated(-eye[0],-eye[1],-eye[2]);
    }
};
Viewport::Viewport():impl_(std::make_unique<Impl>()) {}
Viewport::~Viewport()=default;
void Viewport::draw(const Config& c,Vec q,Vec measured,Vec target,Vec centre,bool showMeasured,
                    bool reachable,bool workspace,int kind,double period,double amplitude,double lift) {
    auto& v=*impl_;
    ImVec2 size=ImGui::GetContentRegionAvail();
    int w=std::max(32,int(size.x)),h=std::max(32,int(size.y));
    v.resize(w,h);
    ImGui::Image((ImTextureID)(intptr_t)v.texture,ImVec2(float(w),float(h)),ImVec2(0,1),ImVec2(1,0));
    if(ImGui::IsItemHovered()) {
        const auto& io=ImGui::GetIO();
        if(ImGui::IsMouseDragging(ImGuiMouseButton_Left)) { v.yaw-=io.MouseDelta.x*.5; v.pitch=std::clamp(v.pitch+io.MouseDelta.y*.4,-85.0,85.0); }
        v.distance=std::clamp(v.distance*std::exp(-io.MouseWheel*.1),100.0,3000.0);
    }
    v.bind_fbo(framebuffer,v.fbo);
    glPushAttrib(GL_ALL_ATTRIB_BITS);
    glViewport(0,0,w,h); glDisable(GL_SCISSOR_TEST); glDisable(GL_TEXTURE_2D);
    glEnable(GL_DEPTH_TEST); glEnable(GL_NORMALIZE); glClearColor(.055f,.07f,.09f,1);
    glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
    glMatrixMode(GL_PROJECTION); glPushMatrix(); glLoadIdentity();
    double aspect=double(w)/h,nearPlane=5;
    glFrustum(-nearPlane*aspect*.45,nearPlane*aspect*.45,-nearPlane*.45,nearPlane*.45,nearPlane,5000);
    glMatrixMode(GL_MODELVIEW); glPushMatrix(); glLoadIdentity(); v.camera();
    glColor3f(.17f,.22f,.28f); glLineWidth(1);
    double floor=-c.geometry.thigh-c.geometry.shank;
    glBegin(GL_LINES);
    for(int i=-500;i<=500;i+=50) { glVertex3d(i,-500,floor);glVertex3d(i,500,floor);glVertex3d(-500,i,floor);glVertex3d(500,i,floor); }
    glEnd();
    glLineWidth(3); glBegin(GL_LINES);
    glColor3f(1,.3f,.3f); vertex({0,0,0});vertex({75,0,0});
    glColor3f(.3f,1,.3f);vertex({0,0,0});vertex({0,75,0});
    glColor3f(.3f,.5f,1);vertex({0,0,0});vertex({0,0,75});glEnd();
    if(workspace) {
        glPointSize(2); glColor3f(.15f,.25f,.35f); glBegin(GL_POINTS);
        for(int a=0;a<8;++a) for(int b=0;b<10;++b) for(int k=0;k<10;++k) {
            Vec angles{radians(c.actuators[0].min_deg+(c.actuators[0].max_deg-c.actuators[0].min_deg)*a/7),
                radians(c.actuators[1].min_deg+(c.actuators[1].max_deg-c.actuators[1].min_deg)*b/9),
                radians(c.actuators[2].min_deg+(c.actuators[2].max_deg-c.actuators[2].min_deg)*k/9)};
            vertex(forward(angles,c.geometry).foot);
        }
        glEnd();
    }
    glEnable(GL_LIGHTING); glEnable(GL_LIGHT0); glEnable(GL_COLOR_MATERIAL);
    GLfloat light[]={.4f,-.5f,1,0}; glLightfv(GL_LIGHT0,GL_POSITION,light);
    auto p=forward(q,c.geometry);
    glColor3f(.85f,.88f,.91f);v.rod({0,0,0},p.hip_plane,8);
    glColor3f(.2f,.65f,.95f);v.rod(p.hip_plane,p.knee,9);
    glColor3f(.95f,.6f,.2f);v.rod(p.knee,p.foot,7);
    Vec axis{0,std::cos(q[0]),std::sin(q[0])};
    glColor3f(.45f,.5f,.6f);
    v.rod({-c.motor_height,0,0},{0,0,0},c.motor_diameter/2);
    v.rod(subtract(p.hip_plane,scale(axis,c.motor_height)),p.hip_plane,c.motor_diameter/2);
    Vec kneeMotor=c.knee_motor_at_hip?subtract(p.hip_plane,scale(axis,c.motor_height+12)):p.knee;
    v.rod(subtract(kneeMotor,scale(axis,c.motor_height)),kneeMotor,c.motor_diameter/2);
    glDisable(GL_LIGHTING);
    if(showMeasured) {
        auto mp=forward(measured,c.geometry); glColor3f(.3f,.95f,.65f);glLineWidth(2);glBegin(GL_LINE_STRIP);
        vertex({0,0,0});vertex(mp.hip_plane);vertex(mp.knee);vertex(mp.foot);glEnd();
    }
    if(kind>0) {
        glColor3f(.5f,.45f,.8f);glLineWidth(1);glBegin(GL_LINE_STRIP);
        for(int i=0;i<=120;++i) vertex(add(centre,pattern(kind,period*i/120,period,amplitude,lift)));
        glEnd();
    }
    if(reachable) glColor3f(.3f,1,.5f); else glColor3f(1,.2f,.2f);
    glLineWidth(2);glBegin(GL_LINES);
    for(int i=0;i<3;++i) { Vec a=target,b=target;a[i]-=9;b[i]+=9;vertex(a);vertex(b); } glEnd();
    glPopMatrix();glMatrixMode(GL_PROJECTION);glPopMatrix();glMatrixMode(GL_MODELVIEW);
    glPopAttrib();v.bind_fbo(framebuffer,0);
}
}
