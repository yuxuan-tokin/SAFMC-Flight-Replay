from pathlib import Path
import ctypes as C
import os, subprocess, shutil, tempfile
here=Path(__file__).resolve().parent
repo=Path(os.environ.get("SIM_HOME",here.parent/"SAFMC-3D"))
src=Path(os.environ.get("SAFMC_HOME",here.parent/'SAFMC_SWARM_SLAM'))
lib=src/'components/nanoslam'
tmp=tempfile.TemporaryDirectory(ignore_cleanup_errors=True)
b=Path(tmp.name)

def build():
    h=(repo/'lightweight/host.c').read_text()
    bridge=(src/'main/slam_bridge.c').read_text()
    i=bridge.index('static void scan_acquire(')
    acquire=bridge[i:bridge.index('\n}',i)+2]
    driver=(here/'bridge.c').read_text().replace('/* ACQUIRE */',acquire)
    h=h[:h.index('void project(')]+driver+'\n'+h[h.index('int add_node'):h.index('typedef struct {double x,y,z;}')]
    for old,new in [('origin.y,0};','origin.y,origin_heading};'),('correction.yaw};','correction.yaw+raw.yaw};'),
                    ('correction.yaw=end[2];','correction.yaw=end[2]-origin_heading;'),
                    ('cosf(end[2]),s=sinf(end[2])','cosf(correction.yaw),s=sinf(correction.yaw)')]:
        assert old in h
        h=h.replace(old,new)
    h=h.replace('k<count;k++','k<(id==self?count:GRAPH_MAX_POSES);k++')
    mav=(src/'main/mavlink_task.c').read_text()
    first=mav.index('if (s_state.last_pos_ms != 0) {',mav.index('case MAVLINK_MSG_ID_LOCAL_POSITION_NED:'))
    last=mav.index('s_state.z  =',first)
    h+="""
#define ESP_LOGW(...)
#define POS_JUMP_MIN_M 0.25f
void odometry(double rows[][5],int n,double out[][3]){
    struct {float slam_off_x,slam_off_y,slam_x,slam_y,x,y;uint32_t pos_boot_ms,last_pos_ms,pos_resets;} s_state={0};
    for(int j=0;j<n;++j){
        double *r=rows[j];
        struct {uint32_t time_boot_ms;float x,y,vx,vy;} pos={r[0],r[1],r[2],r[3],r[4]};
        if(!j||pos.time_boot_ms!=s_state.pos_boot_ms){
""" + mav[first:last] + """
        s_state.pos_boot_ms=pos.time_boot_ms;s_state.last_pos_ms=1;
        }
        out[j][0]=s_state.slam_x;out[j][1]=s_state.slam_y;out[j][2]=s_state.pos_resets;
    }
}
"""
    (b/'host.c').write_text(h)
    # Observe identical projection branches in a private copy. Only original outputs enter SLAM.
    scan=(lib/'scan.c').read_text()
    shadow=scan[scan.index('int scan_project_sensor('):]
    for old,new in [('int scan_project_sensor(', 'static int trace('),('float ty) {','float ty,int *z) {'),
                    ('int hits = 0','int eligible=0, hidden=0; int hits = 0'),
                    ('if (fabsf(v.z) > .173648178f) continue;', '''if (fabsf(v.z) > .173648178f) {
                        z[11]++;
                        int r=lrintf(dist[i]/(co[col]*co[row]));
                        if((status[i]==5||status[i]==9)&&r>=SCAN_MIN_VALID_MM&&r<=SCAN_MAX_VALID_MM) hidden++;
                        continue;
                    } eligible++;'''),
                    ('ranges[hits++]','z[12]++; ranges[hits++]'),('++clear;', 'z[13]++; ++clear;'),
                    ('obstructed = true;', 'z[14]++; obstructed = true;'),
                    ('if (!hits &&','if(eligible<SCAN_MIN_ROWS) z[18]++; if(hits<SCAN_MIN_ROWS && hits+hidden>=SCAN_MIN_ROWS) z[19]++; if (!hits &&'),
                    ('if (hits < SCAN_MIN_ROWS) {','if (hits < SCAN_MIN_ROWS) { z[15]++;'),
                    ('> SCAN_MAX_ROW_SPREAD_MM) {','> SCAN_MAX_ROW_SPREAD_MM) { z[16]++;'),
                    ]:
        assert old in shadow,old
        shadow=shadow.replace(old,new)
    (b/'observer.c').write_text('#include "scan.c"\n#include <assert.h>\n#include <string.h>\n'+shadow+'''
void audit(scan_frame_t*f,int s,int side,const int16_t*d,const uint8_t*u,const float*q,float h,float x,float y,int*z){
    scan_frame_t copy={0};
    trace(&copy,s,side,d,u,q,h,x,y,z);
    assert(!memcmp(f->xy[s],copy.xy[s],sizeof f->xy[s]));
    for(int j=0;j<side;j++) if(f->xy[s][j].x==INT16_MAX) z[17]++;
}
''')
    sources=[lib/x.strip() for x in (lib/'CMakeLists.txt').read_text().splitlines()
             if x.strip().endswith('.c') and x.strip()!='scan.c']
    subprocess.run(['gcc','-shared','-fPIC','-O2',*['-I'+str(x) for x in (lib,lib/'icp',lib/'ls-slam',src/'main')],
                    b/'host.c',b/'observer.c',src/'main/motion_history.c',*sources,*(['-static','-lwinpthread'] if os.name=='nt' else []),'-lm','-o',b/'core.dll'],check=True)

def instance(name,i):
    file=b/(name+str(i)+'.dll')
    shutil.copy(b/'core.dll',file)
    l=C.CDLL(str(file))
    P,I=C.c_void_p,C.c_int
    l.odometry.argtypes=[P,I,P]
    l.capture.argtypes=[I,P,P,P,I,P,P]
    l.solve.argtypes=[I,I,P]
    l.render.argtypes=[I,I,P]
    assert l.initialize(i)==1436
    return l

def network():
    code=(repo/'lightweight/network.py').read_text()
    # Two participants. Preserve all three retry attempts.
    code=code.replace('range(3)','range(len(self.libs))').replace('for attempt in range(len(self.libs))','for attempt in range(3)')
    code=code.replace('[0]*3','[0]*len(self.libs)').replace('range(owner+1,3)','range(owner+1,len(self.libs))')
    code=code.replace('< self.count:', '< self.count[owner]:')
    ns={}
    exec(compile(code,'network.py','exec'),ns)
    return ns['Network']
