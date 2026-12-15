// Replay the firmware acquisition loop against a timeline of recorded events.
typedef struct {float slam_x,slam_y,heading;} drone_state_t;
typedef struct {int valid; int64_t measurement_px4_us; int16_t distance_mm[64]; uint8_t target_status[64];} tof_frame_t;
typedef struct {int sensor_ok[8]; tof_frame_t frame[8];} tof_scan_t;
typedef int TickType_t;
#define TOF_NATIVE_SIDE 8
#define xTaskGetTickCount() 0
#define pdMS_TO_TICKS(t) (t)
#define vTaskDelay(t) ((void)0)
#define vTaskDelayUntil(p,t) (++idx)
#define ESP_LOGI(...)
static int idx;
static int *counts;
static double (*states)[7],(*frames)[136],(*track)[7];
static int ntrack;
static float origin_heading;
static drone_state_t mavlink_get_state(void){
    double *v=states[idx];
    return (drone_state_t){v[1],v[2],v[3]};
}
static int64_t esp_timer_get_time(void){return states[idx][0];}
static clock_sync_status_t mavlink_clock_status(void){
    return (clock_sync_status_t){.offset_us=states[idx][4],.locked=states[idx][5]};
}
static tof_scan_t tof_get_scan(void){
    tof_scan_t raw={0};
    memset(&history,0,sizeof history);
    for(int j=0;j<ntrack;j++){
        double *d=track[j];
        if(d[0]>esp_timer_get_time()+60000) break;
        float v[]={d[3],d[4],d[5],d[6]};
        motion_push(d[1]?&history.attitude:&history.position,d[2],v);
    }
    for(int i=0;i<8;i++){
        double *v=frames[idx*8+i];
        if(!v[0]){counts[0]++; continue;}
        tof_frame_t *f=&raw.frame[i];
        f->valid=raw.sensor_ok[i]=1;
        clock_sync_status_t sync={.offset_us=v[4],.locked=v[5]};
        int64_t t=motion_measurement_us(v[1],v[2],1000000/(int)v[6],v[7]*1000,(int)v[3]&4,sync);
        f->measurement_px4_us=t;
        for(int j=0;j<64;j++){f->distance_mm[j]=v[8+j];f->target_status[j]=v[72+j];}
        int64_t age=esp_timer_get_time()+mavlink_clock_status().offset_us-t;
        if((int)v[3]&4) counts[1]++;
        else if(!sync.locked||!mavlink_clock_status().locked) counts[2]++;
        else if(!t||age<0) counts[3]++;
        else if(age>100000) counts[4]++;
        if(!v[1]) counts[9]++;
        else if(v[2]-v[1]>1000000/(int)v[6]) counts[10]++;
    }
    return raw;
}
static int failure(motion_track_t *tr,int64_t t){
    int64_t lo=-1,hi=INT64_MAX;
    for(int j=0;j<tr->count;j++){
        int64_t u=1000LL*tr->samples[j].ms;
        if(u<=t&&u>lo)lo=u;
        if(u>=t&&u<hi)hi=u;
    }
    return lo<0||hi==INT64_MAX?1:hi-lo>110000?2:0;
}
static bool mavlink_motion_at(int64_t t,motion_pose_t *p){
    if(motion_lookup(&history,t,p)){counts[8]++;return true;}
    int a=failure(&history.attitude,t),b=failure(&history.position,t);
    counts[a==1||b==1?5:a||b?6:7]++;
    counts[20+a]++;counts[23+b]++;
    return false;
}
extern void audit(scan_frame_t*,int,int,const int16_t*,const uint8_t*,const float*,float,float,float,int*);
static int observe(scan_frame_t*f,int s,int side,const int16_t*d,const uint8_t*u,const float*q,float h,float x,float y){
    int r=scan_project_sensor(f,s,side,d,u,q,h,x,y);
    audit(f,s,side,d,u,q,h,x,y,counts);
    return r;
}
#define scan_project_sensor(...) observe(__VA_ARGS__)
 /* ACQUIRE */
#undef scan_project_sensor
int capture(int k,double st[][7],double fr[][136],double tr[][7],int n,int *out,float *initial){
    states=st;frames=fr;track=tr;ntrack=n;counts=out;idx=0;
    memset(&scan,0,sizeof scan);scan.pose=k;
    origin.x=st[0][1];origin.y=st[0][2];origin_heading=st[0][3];
    if(!k)correction=(slam_pose_t){initial[0],initial[1],initial[2]};
    scan_acquire(&scan,origin.x,origin.y,origin_heading);
    return scan_count_valid(&scan);
}
