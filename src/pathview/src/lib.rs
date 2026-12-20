// SPDX-License-Identifier: GPL-2.0-or-later
mod store;
// LinuxCNC PathView. A dedicated offscreen color + depth snapshot.
// No machine state or interpreter calls. Caller owns the current GLX context.
use std::ffi::c_void;
#[link(name="GL")]
extern "C" {
    fn glXGetCurrentContext()->*mut c_void;
    fn glGetIntegerv(k:u32,v:*mut i32);
    fn glGetError()->u32;
    fn glGenFramebuffers(n:i32,p:*mut u32);
    fn glGenRenderbuffers(n:i32,p:*mut u32);
    fn glBindFramebuffer(t:u32,b:u32);
    fn glBindRenderbuffer(t:u32,b:u32);
    fn glRenderbufferStorage(t:u32,fmt:u32,w:i32,h:i32);
    fn glFramebufferRenderbuffer(t:u32,a:u32,rt:u32,r:u32);
    fn glCheckFramebufferStatus(t:u32)->u32;
    fn glDeleteRenderbuffers(n:i32,p:*const u32);
    fn glDeleteFramebuffers(n:i32,p:*const u32);
    fn glBlitFramebuffer(a:i32,b:i32,c:i32,d:i32,e:i32,f:i32,g:i32,h:i32,m:u32,filter:u32);
}
const FB:u32=0x8D40;
const RB:u32=0x8D41;
const READ:u32=0x8CA8;
const DRAW:u32=0x8CA9;
pub struct Frame { ctx:usize, f:u32, buffers:[u32;2], size:(i32,i32), valid:bool }
unsafe fn get(k:u32)->i32 {let mut v=0;glGetIntegerv(k,&mut v);v}
unsafe fn context()->usize {glXGetCurrentContext() as usize}
impl Frame {
    unsafe fn clear(&mut self){
        glDeleteRenderbuffers(2,self.buffers.as_ptr());
        glDeleteFramebuffers(1,&self.f);
        self.buffers=[0;2]; self.f=0; self.valid=false;
    }
    unsafe fn allocate(&mut self,w:i32,h:i32,stencil:bool)->bool {
        self.clear();
        let old=get(0x8CA7);
        glGenFramebuffers(1,&mut self.f);
        glGenRenderbuffers(2,self.buffers.as_mut_ptr());
        if self.f==0 || self.buffers.contains(&0){return false}
        glBindFramebuffer(FB,self.f);
        let (attachment,fmt)=if stencil {(0x821A,0x88F0)} else {(0x8D00,0x81A6)};
        for (i,(a,format)) in [(0x8CE0,0x8058),(attachment,fmt)].iter().copied().enumerate(){
            glBindRenderbuffer(RB,self.buffers[i]);
            glRenderbufferStorage(RB,format,w,h);
            glFramebufferRenderbuffer(FB,a,RB,self.buffers[i]);
        }
        let complete=glCheckFramebufferStatus(FB)==0x8CD5;
        glBindRenderbuffer(RB,old as u32);
        glBindFramebuffer(FB,0);
        self.size=(w,h);
        glGetError()==0 && complete
    }
}
#[no_mangle]
pub unsafe extern "C" fn pv_create()->*mut Frame {
    let ctx=context();
    if ctx==0 {return std::ptr::null_mut()}
    Box::into_raw(Box::new(Frame{ctx,f:0,buffers:[0;2],size:(0,0),valid:false}))
}
#[no_mangle]
pub unsafe extern "C" fn pv_copy(ptr:*mut Frame,w:i32,h:i32,restore:i32)->i32{
    let s=&mut *ptr;
    if s.ctx!=context() || w<1 || h<1 || w>8192 || h>8192 {return 0}
    // Only default, single-sample, back-buffered GLX surfaces.
    if get(0x8CAA)!=0 || get(0x8CA6)!=0 || get(0x80A9)!=0 ||
       get(0x0C02)!=0x0405 || get(0x0C01)!=0x0405 || get(0x0D56)!=24 || glGetError()!=0 {return 0}
    if restore!=0 && (!s.valid || s.size!=(w,h)){return 0}
    if s.f==0 || s.size!=(w,h) {
        let stencil=get(0x0D57)>0;
        if !s.allocate(w,h,stencil){return 0}
    }
    let target=if restore!=0 {READ} else {DRAW};
    glBindFramebuffer(target,s.f);
    glBlitFramebuffer(0,0,w,h,0,0,w,h,0x4100,0x2600);
    glBindFramebuffer(target,0);
    s.valid=glGetError()==0;
    s.valid as i32
}
#[no_mangle]
pub unsafe extern "C" fn pv_free(ptr:*mut Frame){
    let mut s=Box::from_raw(ptr);
    if s.ctx==context(){s.clear()}
}
