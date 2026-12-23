"""Compare the C and Rust queue and cycle implementations without loading HAL."""
from pathlib import Path
import os
import re
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
SRC = HERE.parents[1]
TP = Path(os.environ["LINUXCNC_REFERENCE_SRC"]) / "emc/tp"


def functions(filename, names):
    """Use whole upstream function definitions. Fail on missing/ambiguous signatures."""
    source = (TP / filename).read_text(encoding="utf8")
    for name in names:
        matches = list(re.finditer(
            rf"^(?:(?:STATIC|static) )?(?:inline )?(?:double|int|void|tp_err_t) {name}\([^;{{]*\)\s*\{{",
            source, re.M))
        if len(matches) != 1:
            raise RuntimeError(f"Review changed definition of {name} in {filename}")
        start = matches[0].start()
        end = source.index("\n}", matches[0].end()) + 2
        yield source[start:end]


def reference():
    # Scalar profile fixtures supply resolved speeds. Path fixtures use upstream
    # feed scaling. Spindle fixtures supply feedback without loading HAL.
    yield """
#include <math.h>
#include "tp_types.h"
#include "blendmath.h"
#include "emcpose.h"
#include "motion_types.h"
#include "runtime.h"
#define MOTION_INVALID_ID INT_MIN
#define MOTION_ID_VALID(x) ((x)!=INT_MIN)
#define tpDebugCycleInfo(...) ((void)0)
#define STATIC static
#define TP_OPTIMIZATION_LAZY
#define tp_info_print(...) ((void)0)
#define tp_debug_json_start(...) ((void)0)
#define tp_debug_json_double(...) ((void)0)
#define tp_debug_json_end(...) ((void)0)
#define rtapi_print_msg(...) ((void)0)
static struct {int arcBlendOptDepth,numSpindles,numDIO,numAIO;
               double maxFeedScale,arcBlendRampFreq;} config;
#define emcmotConfig (&config)
int pmErrno;
#define tc_debug_print(...) ((void)0)
#define tp_debug_print(...) ((void)0)
typedef struct {double spindleRevs,spindleSpeedIn,speed;
                int direction,at_speed,spindle_index_enable;} spindle_status_t;
static struct {int stepping,spindleSync,tcqlen,enables_new,enables_queued;
               double net_feed_scale,current_vel,requested_vel,distance_to_go;
               EmcPose dtg; spindle_status_t spindle_status[EMCMOT_MAX_SPINDLES];} status;
#define emcmotStatus (&status)
static int resolve_feed;
static double resolved(const TP_STRUCT *, const TC_STRUCT *);
static double tpGetRealTargetVel(const TP_STRUCT *tp, const TC_STRUCT *tc) {
    if (resolve_feed) return resolved(tp,tc);
    return tc ? tc->target_vel : 0.;
}
double pmSqrt(double x) {return x>0. ? sqrt(x) : 0.;}
"""
    yield from functions("tc.c", ["tcFindBlendTolerance", "tcCanConsume"])
    yield from functions("blendmath.c", ["fsign","sat_inplace","saturate","bisaturate",
                                        "blendComputeParameters","blendCheckConsume"])
    yield from functions("tc.c", ["tcGetTarget","tcGetDistanceToGo",
                                 "tcGetOverallMaxAccel","tcGetTangentialMaxAccel"])
    yield from functions("tp.c", ["tpGetRealFinalVel","tcUpdateDistFromAccel",
                                  "tpCalculateTrapezoidalAccel","tpCalculateRampAccel"])
    # Reuse the ramp selection and trapezoid fallback from the cycle loop.
    source = (TP/"tp.c").read_text(encoding="utf8")
    begin = source.index("// Update the start velocity if we're not blending yet")
    end = source.index("tpDebugCycleInfo(",begin)
    yield """
void profile_step(TP_STRUCT *tp, TC_STRUCT *tc, const TC_STRUCT *nexttc,
                  int stepping, double *out_a, double *out_d) {
    status.stepping = stepping;
"""
    yield source[begin:end]
    yield "*out_a = acc; *out_d = vel_desired; }"
    yield from functions("tc.c", ["tcPureRotaryCheck","tcGetMaxTargetVel"])
    yield from functions("tp.c", ["tpGetMaxTargetVel","tpCalculateOptimizationInitialVel",
                                 "tpComputeOptimalVelocity","tpRunOptimization",
                                 "tcSetSplitCycle","tpCheckEndCondition"])
    yield from functions(SRC/"libnml/posemath/_posemath.c", [
        "pmCartMagSq","pmCartCartAdd","pmCartScalMultEq","pmCartScalMult",
        "pmCartUnitEq","pmCartUnit","pmCartLinePoint","pmCirclePoint"])
    yield from functions("spherical_arc.c", ["arcPoint"])
    yield from functions("blendmath.c", ["pmCircleAngleFromParam","printSpiralArcLengthFit",
                                        "findSpiralArcLengthFit","pmCircleAngleFromProgress"])
    yield from functions(SRC/"emc/nml_intf/emcpose.c", ["pmCartesianToEmcPose"])
    yield from functions("tc.c", ["tcGetPosReal"])
    yield "#define IS_FUZZ(a,fuzz) (fabs(a)<(fuzz))"
    yield from functions(SRC/"libnml/posemath/_posemath.c",
                         ["pmCartCartSub","pmCartMag","pmCartInfNorm","pmCartLineInit"])
    yield from functions("tp.c", ["tpGetSignedSpindlePosition","tpUpdateRigidTapState",
                                  "tpSyncVelocityMode","tpSyncPositionMode"])
    yield """
void sync_tick(TP_STRUCT *tp,double feedback,double measured,int dir,double *speed,double *history) {
    TC_STRUCT *s=tcqItem(&tp->queue,0), *n=tcqItem(&tp->queue,1);
    status.spindle_status[0]=(spindle_status_t){feedback,measured,*speed,dir};
    if(s->motion_type==TC_RIGIDTAP) tpUpdateRigidTapState(tp,s);
    if(s->synchronized==TC_SYNC_POSITION) tpSyncPositionMode(tp,s,n);
    else if(s->synchronized==TC_SYNC_VELOCITY) tpSyncVelocityMode(tp,s,n);
    *speed=status.spindle_status[0].speed;
}
"""
    yield from functions("tp.c", ["tpGetFeedScale", "tpCalculateTriangleVel"])
    for fn in functions("tp.c", ["tpGetRealTargetVel"]):
        yield fn.replace("tpGetRealTargetVel", "resolved")
    yield from functions(SRC/"libnml/posemath/_posemath.c", ["pmCartCartDot"])
    yield from functions("blendmath.c", ["findIntersectionAngle"])
    yield from functions(SRC/"libnml/posemath/_posemath.c", ["pmCartCartCross","pmCartCartAddEq"])
    yield from functions("spherical_arc.c",["arcInitFromPoints","arcLength","arcTangent"])
    yield from functions("blendmath.c",["blendFindPoints3","arcFromBlendPoints3"])
    yield from functions(SRC/"libnml/posemath/_posemath.c", ["pmCartNegEq","pmCartCartSubEq"])
    yield from functions(SRC/"libnml/posemath/_posemath.c", ["pmCartLineStretch","pmCircleStretch"])
    yield from functions("blendmath.c",["negate","quadraticFormula","findTrimAngle",
        "blendLineArcPostProcess","blendArcLinePostProcess","blendArcArcPostProcess"])
    yield from functions("tp.c",["tpIsMoving","tpSetRunDir"])
    yield """
int runtime_direction(TP_STRUCT *tp,Runtime *r,int dir) {
    status.current_vel=r->velocity;
    return tpSetRunDir(tp,dir);
}
int planner_fillet(const PmCartLine *a,const PmCartLine *b,double radius,double trim,
                   double theta,int consume,SphericalArc *out) {
    BlendGeom3 g={.P=a->end,.u1=a->uVec,.u2=b->uVec,.u_tan1=a->uVec,.u_tan2=b->uVec};
    BlendParameters p={.R_plan=radius,.d_plan=trim,.theta=theta,
                       .line_length=consume?a->tmag-trim:0.};
    BlendPoints3 pts={0};
    pmCartCartCross(&g.u1,&g.u2,&g.binormal);
    pmCartCartSub(&g.u2,&g.u1,&g.normal);
    if(pmCartUnitEq(&g.normal) || pmCartUnitEq(&g.binormal)) return TP_ERR_GEOM;
    int rc=blendFindPoints3(&pts,&g,&p);
    return rc?rc:arcFromBlendPoints3(out,&pts,&g,&p);
}
"""
    yield from functions("tc.c", ["tcIsBlending","tcCircleStartAccelUnitVector",
                                  "tcCircleEndAccelUnitVector","tcGetStartAccelUnitVector",
                                  "tcGetEndAccelUnitVector","tcGetPos","tcGetEndpoint","tcClearFlags"])
    yield from functions(SRC/"emc/nml_intf/emcpose.c", ["emcPoseZero","emcPoseValid",
                         "emcPoseAdd","emcPoseSub","emcPoseSelfAdd","emcPoseSelfSub"])
    yield from functions("tp.c", ["tpAddCurrentPos","tpUpdateCycle","tpComputeBlendVelocity",
                                  "tpUpdateBlend"])
    yield """
static Runtime *fixture;
#define _DioWrite(i,v) fixture->digital(i,v)
#define _AioWrite(i,v) fixture->analog(i,v)
#define _SetRotaryUnlock(axis,v) (fixture->unlock_request=(v))
#define _GetRotaryIsUnlocked(axis) (fixture->unlocked)
"""
    yield from functions("tp.c", ["tpResume","tpToggleDIOs","tpUpdateInitialStatus",
        "tpUpdateMovementStatus","tpSetRotaryUnlock","tpGetRotaryIsUnlocked",
        "tpHandleAbort","tpAllSpindlesAtSpeed","tpCheckAtSpeed","tpActivateSegment","tpCompleteSegment",
        "tpHandleEmptyQueue","tpDoParabolicBlending","tpHandleSplitCycle",
        "tpHandleRegularCycle","tpRunCycle"])
    yield """
int runtime_tick(TP_STRUCT *tp,Runtime *r) {
    fixture=r;
    resolve_feed=1;
    config.numSpindles=r->spindle_count;
    config.numDIO=r->digital_count;
    config.numAIO=r->analog_count;
    config.arcBlendRampFreq=r->frequency;
    config.maxFeedScale=r->feed.maximum;
    status.stepping=0;
    status.spindleSync=r->synced;
    status.net_feed_scale=r->feed.scale;
    for(int i=0;i<config.numSpindles;i++) status.spindle_status[i].at_speed=r->at_speed[i];
    status.distance_to_go=r->remaining;
    status.dtg=r->dtg;
    spindle_status_t *sp=&status.spindle_status[tp->spindle.spindle_num];
    sp->spindle_index_enable=r->index_enable;
    sp->spindleRevs=r->spindle.feedback;
    sp->spindleSpeedIn=r->spindle.measured;
    sp->direction=r->spindle.direction;
    sp->speed=r->spindle.speed;
    r->unlock_request=-1;
    int rc=tpRunCycle(tp,1000000);
    r->spindle.speed=sp->speed;
    r->index_enable=sp->spindle_index_enable;
    r->synced=status.spindleSync;
    r->remaining=status.distance_to_go;
    r->velocity=status.current_vel;
    r->requested=status.requested_vel;
    r->dtg=status.dtg;
    return rc;
}
int planner_circle(const PmCircle *c, const SpiralArcLengthFit *f, double d, PmCartesian *p) {
    double angle;
    int rc=pmCircleAngleFromProgress(c,f,d,&angle);
    return rc ? rc : pmCirclePoint(c,angle,p);
}
int optimize_path(TP_STRUCT *tp, int depth, double scale) {
    config.arcBlendOptDepth=depth;
    config.maxFeedScale=scale;
    return tpRunOptimization(tp);
}
int run_tick(TP_STRUCT *tp,int stepping,double scale) {
    resolve_feed=1;
    config.maxFeedScale=1.5;
    status.net_feed_scale=scale;
    status.stepping=stepping;
    TC_STRUCT *tc=tcqItem(&tp->queue,0), *nexttc=tcqItem(&tp->queue,1);
    if(!tc) return -1;
    TC_STRUCT *first=tc;
    if(tc->remove) return 1;
    if(tc->splitting) {
        tc->progress=tcGetTarget(tc,tp->reverse_run);
        tc->remove=1;
        if(!nexttc) return 1;
"""
    start = source.index("switch (tc->term_cond)",source.index("STATIC int tpHandleSplitCycle("))
    yield source[start:source.index("tpUpdateCycle(tp, nexttc, next2tc);",start)]
    yield """
        tc=nexttc;
        nexttc=next2tc;
    } else tc->cycle_time=tp->cycleTime;
    tpUpdateCycle(tp,tc,nexttc);
    if(first==tc && nexttc && tc->term_cond==TC_TERM_COND_PARABOLIC) {
        if(tc->motion_type!=TC_LINEAR || nexttc->motion_type!=TC_LINEAR) return -1;
        tpComputeBlendVelocity(tc,nexttc,resolved(tp,tc),resolved(tp,nexttc),
                               &tc->blend_vel,&nexttc->blend_vel,NULL);
        if(tcIsBlending(tc)) tpUpdateBlend(tp,tc,nexttc);
    }
    return first->remove;
}
"""


def compare(work):
    ref = work/"reference.c"
    ref.write_text("\n".join(reference()), encoding="utf8")
    obj = work/"planner.o"
    subprocess.run(["rustc","--edition=2021","--crate-type=lib","--emit=obj",
                    "-Cpanic=abort","-O",str(HERE/"src/lib.rs"),"-o",str(obj)],check=True)
    flags = [os.getenv("CC","gcc"),"-O2","-ffp-contract=off","-I",str(HERE)]
    # Discard unused Rust sections in both the direct and archive link tests.
    link = ["-Wl,--gc-sections"] if sys.platform.startswith("linux") else []
    for folder in ("emc/tp","emc/motion","emc/nml_intf","libnml/posemath","rtapi"):
        flags += ["-I",str(SRC/folder)]
    def run(name,*sources):
        exe = work/(name+".exe")
        subprocess.run([*flags,str(HERE/"trace.c"),str(HERE/"path_trace.c"),
                        *map(str,sources),*link,"-lm","-o",str(exe)],check=True)
        return subprocess.check_output([str(exe)])
    expected = run("stock",TP/"tcq.c",ref)
    objects = [obj]
    for name in ("bridge", "queue_adapter", "blend_adapter"):
        target = work/(name+".o")
        subprocess.run([*flags,"-c",str(HERE/(name+".c")),"-o",str(target)],check=True)
        objects.append(target)
    actual = run("rust",*objects)
    integration=work/"enqueue.exe"
    archive=work/"liblinuxcnc_planner_sim.a"
    subprocess.run([os.getenv("AR","ar"),"rcs",str(archive),*map(str,objects)],check=True)
    subprocess.run([*flags,str(HERE/"enqueue_test.c"),str(archive),
                    *link,"-lm","-o",str(integration)],check=True)
    subprocess.run([str(integration)],check=True)
    if (expected.count(b"X ") != 80*11 or expected.count(b"N ") != 120*101
            or expected.count(b"S ") != 60*200 or expected.count(b"R ") != 24*10
            or expected.count(b"M ") < 72 or expected.count(b"C ") < 56
            or expected.count(b"F ") != 540 or expected.count(b"V ") < 16
            or expected.count(b"J ") < 12 or expected.count(b"H ") != 3*2400
            or expected.count(b"Z ") != 2048
            or expected.count(b"D ") != 208 or expected.count(b"A ") != 104):
        raise SystemExit("Incomplete planner trace")
    if b"BAD SEGMENT COPY" in expected or b"BAD SEGMENT COPY" in actual:
        raise SystemExit("Invalid segment data")
    if expected != actual:
        for i,(a,b) in enumerate(zip(expected.splitlines(),actual.splitlines())):
            if a != b:
                raise SystemExit(f"Trace {i}: C={a!r} Rust={b!r}")
        raise SystemExit("Trace length mismatch")
    print(expected.count(b"Q "), "queue operations,", expected.count(b"P "), "cycles and",
          expected.count(b"B "), "blend cases matched")
    print(expected.count(b"L "), "lookahead records,", expected.count(b"G "), "geometry points,",
          expected.count(b"N "), "nine-axis poses,",expected.count(b"T "), "path cycles and",
          expected.count(b"X "), "handoffs matched")
    print(expected.count(b"M "), "parabolic cycles,",expected.count(b"S "),
          "spindle samples and",expected.count(b"R "),"rigid tap samples matched")
    print(expected.count(b"C "), "tpRunCycle calls,", expected.count(b"D "),
          "digital writes and",expected.count(b"A "),"analog writes matched")
    print(expected.count(b"H "), "junctions and",expected.count(b"Z "),"resize pairs matched")
    print(expected.count(b"F "), "fillets,",expected.count(b"J "), "fillet cycles and",
          expected.count(b"V "), "direction-change cycles matched")


if __name__ == "__main__":
    import argparse
    import shutil
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive",type=Path,help="Save the tested simulation archive")
    args=parser.parse_args()
    with tempfile.TemporaryDirectory() as td:
        compare(Path(td))
        if args.archive:
            shutil.copyfile(Path(td)/"liblinuxcnc_planner_sim.a",args.archive)
