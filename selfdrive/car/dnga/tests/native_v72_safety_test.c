// Host C exercise for exact V7.2 BENCH-ONLY safety prototype.
// A green test proves V7.2 stays TX-locked, not that steering is road-safe.
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef struct {
  uint32_t addr;
  int bus;
  int len;
  uint8_t data[8];
} CANPacket_t;
#define GET_ADDR(m) ((m)->addr)
#define GET_BUS(m) ((m)->bus)
#define GET_LEN(m) ((m)->len)
#define GET_BYTE(m,b) ((m)->data[b])
#define UNUSED(x) ((void)(x))

typedef struct {
  const int addr, bus, len;
  const bool check_checksum;
  const uint8_t max_counter;
  const uint32_t expected_timestep;
} CanMsgCheck;
typedef struct {
  const CanMsgCheck msg[3];
  bool msg_seen;
  int index;
  bool valid_checksum;
  int wrong_counters;
  uint8_t last_counter;
  uint32_t last_timestamp;
  bool lagging;
} AddrCheckStruct;
typedef struct { AddrCheckStruct *check; int len; } addr_checks;
typedef const addr_checks *(*safety_hook_init)(int16_t);
typedef int (*rx_hook)(CANPacket_t *);
typedef int (*tx_hook)(CANPacket_t *);
typedef int (*tx_lin_hook)(int,uint8_t *,int);
typedef int (*fwd_hook)(int,CANPacket_t *);
typedef struct {
  safety_hook_init init;
  rx_hook rx;
  tx_hook tx;
  tx_lin_hook tx_lin;
  fwd_hook fwd;
} safety_hooks;

static bool controls_allowed = false;
static uint32_t mock_now = 5000000U;
static uint32_t microsecond_timer_get(void) { return mock_now; }
static int nooutput_tx_lin_hook(int bus,uint8_t *data,int len) {
  UNUSED(bus);UNUSED(data);UNUSED(len);return 0;
}
static bool addr_safety_check(CANPacket_t *m,const addr_checks *checks,
                              uint8_t (*get)(CANPacket_t *),
                              uint8_t (*calc)(CANPacket_t *),
                              uint8_t (*counter)(CANPacket_t *)) {
  UNUSED(counter);
  return checks->len == 1 && checks->check[0].msg[0].addr == (int)m->addr &&
    checks->check[0].msg[0].bus == m->bus &&
    checks->check[0].msg[0].len == m->len && get(m) == calc(m);
}

#include "panda/board/safety/safety_dnga_v72.h"
#include "panda/board/safety/safety_dnga_v6_stocklong_bench.h"
#include "selfdrive/car/dnga/tests/dnga_auth_policy.h"

static int failed = 0;
static int count = 0;
static void check(const char *label, bool ok) {
  count++;
  printf("%s %s\n", ok ? "PASS" : "FAIL", label);
  if (!ok) failed++;
}
static CANPacket_t msg(uint32_t addr,int bus,int len) {
  CANPacket_t m={0};
  m.addr=addr;m.bus=bus;m.len=len;
  return m;
}
static void checksum(CANPacket_t *m) {
  int sum=(int)m->addr + 7 + 1 + (m->addr==0x1D0U ? 1 : 2);
  for(int i=0;i<7;i++)sum+=m->data[i];
  m->data[7]=(uint8_t)(sum&255);
}
static CANPacket_t steer(int cmd, int cnt, bool request) {
  CANPacket_t m=msg(0x1D0U,0,8);
  int raw=cmd&0x7FF;
  m.data[0]=(uint8_t)(raw>>3);
  m.data[1]=(uint8_t)(((raw&7)<<5)|(cnt&15));
  m.data[2]=request ? 0x60U : 0x40U;
  m.data[3]=0x40U;
  checksum(&m);
  return m;
}
static CANPacket_t camera(bool engaged) {
  CANPacket_t m=msg(0x273U,2,8);
  m.data[1]=engaged?0x22U:0x00U;
  m.data[6]=engaged?0x40U:0x00U;
  checksum(&m);
  return m;
}
static void set_dummy_fresh_inputs(void) {
  controls_allowed=true; // host fixture only: never set by actual V7.2 RX
  dnga_v72_cam_known=true;
  dnga_v72_cam_engaged=true;
  dnga_v72_brake_known=true;
  dnga_v72_gas_known=true;
  dnga_v72_driver_known=true;
  dnga_v72_brake=false;
  dnga_v72_gas=false;
  dnga_v72_driver_torque=0;
  dnga_v72_cam_ts=mock_now;
  dnga_v72_brake_ts=mock_now;
  dnga_v72_gas_ts=mock_now;
  dnga_v72_driver_ts=mock_now;
  dnga_v72_last_counter=-1;
  dnga_v72_last_torque=0;
}

int main(void) {
  const addr_checks *checks=dnga_v72_hooks.init(0);
  check("start with controls disallowed",!controls_allowed);
  check("verified camera RX list nonempty",checks!=NULL && checks->len==1);
  check("0x273 has checksum and freshness metadata",
    checks->check[0].msg[0].check_checksum &&
    checks->check[0].msg[0].expected_timestep==50000U);

  CANPacket_t c=camera(true);
  check("camera valid rx",dnga_v72_hooks.rx(&c)==1 && dnga_v72_cam_known);
  check("camera cannot self-authorize steering",!controls_allowed);
  CANPacket_t s=steer(5,0,true);
  check("host TX LOCKED even on valid steer",dnga_v72_hooks.tx(&s)==0);
  check("host 0x271 locked",dnga_v72_hooks.tx(&(CANPacket_t){.addr=0x271U,.bus=0,.len=8})==0);
  check("host 0x273 locked",dnga_v72_hooks.tx(&(CANPacket_t){.addr=0x273U,.bus=0,.len=8})==0);
  check("factory camera braking forwards",dnga_v72_hooks.fwd(2,&(CANPacket_t){.addr=0x271U,.bus=2,.len=8})==0);
  check("factory camera accel forwards",dnga_v72_hooks.fwd(2,&(CANPacket_t){.addr=0x273U,.bus=2,.len=8})==0);
  check("factory camera HUD forwards",dnga_v72_hooks.fwd(2,&(CANPacket_t){.addr=0x274U,.bus=2,.len=8})==0);
  check("factory camera steer forwards in locked mode",dnga_v72_hooks.fwd(2,&(CANPacket_t){.addr=0x1D0U,.bus=2,.len=8})==0);
  check("powertrain to camera forwards",dnga_v72_hooks.fwd(0,&s)==2);
  check("unconnected bus not forwarded",dnga_v72_hooks.fwd(1,&s)==-1);
  check("LIN TX blocked",dnga_v72_hooks.tx_lin(0,NULL,0)==0);
  // BukaPilot staging's host allowlist is not the stock-ACC ownership policy.
  // Check every address from that list: host TX remains denied and original
  // camera traffic remains forwarded in the V7.2 bench configuration.
  const uint32_t buka_addrs[] = {464U,628U,625U,627U,519U,520U,2015U};
  for (unsigned int i=0; i<sizeof(buka_addrs)/sizeof(buka_addrs[0]); i++) {
    CANPacket_t candidate=msg(buka_addrs[i],0,(buka_addrs[i]==519U || buka_addrs[i]==520U)?6:8);
    check("BukaPilot allowlist address cannot unlock V7.2 host TX",dnga_v72_hooks.tx(&candidate)==0);
    candidate.bus=2;
    check("camera traffic not statically blocked by BukaPilot allowlist",dnga_v72_hooks.fwd(2,&candidate)==0);
  }


  // Isolated candidate policy: tests cannot unlock actual TX.
  set_dummy_fresh_inputs();
  s=steer(5,0,true);
  check("candidate accepts properly encoded small torque",dnga_v72_steer_candidate_ok(&s));
  check("actual TX still LOCKED after synthetic candidate",dnga_v72_hooks.tx(&s)==0);
  CANPacket_t bad_counter=steer(10,3,true);
  check("counter replay/jump rejected",!dnga_v72_steer_candidate_ok(&bad_counter));
  s=steer(50,1,true);
  check("per-frame torque jump rejected",!dnga_v72_steer_candidate_ok(&s));
  s=steer(15,1,true);
  check("allowed increment within provisional limit",dnga_v72_steer_candidate_ok(&s));
  s=steer(256,2,true);
  check("torque absolute limit rejected",!dnga_v72_steer_candidate_ok(&s));
  s=steer(0,2,true);
  s.data[7]^=0xFFU;
  check("bad steering checksum rejected",!dnga_v72_steer_candidate_ok(&s));
  s=steer(0,2,true);s.len=4;
  check("bad steering length rejected",!dnga_v72_steer_candidate_ok(&s));
  s=steer(10,2,false);
  check("nonzero torque without request rejected",!dnga_v72_steer_candidate_ok(&s));

  set_dummy_fresh_inputs();controls_allowed=false;
  s=steer(5,0,true);
  check("disengaged candidate blocked",!dnga_v72_steer_candidate_ok(&s));
  set_dummy_fresh_inputs();dnga_v72_brake=true;
  check("brake override candidate blocked",!dnga_v72_steer_candidate_ok(&s));
  set_dummy_fresh_inputs();dnga_v72_gas=true;
  check("gas override candidate blocked",!dnga_v72_steer_candidate_ok(&s));
  set_dummy_fresh_inputs();dnga_v72_driver_torque=30;
  check("driver torque candidate blocked",!dnga_v72_steer_candidate_ok(&s));
  set_dummy_fresh_inputs();dnga_v72_cam_ts=mock_now-200000U;
  check("stale camera candidate blocked",!dnga_v72_steer_candidate_ok(&s));
  set_dummy_fresh_inputs();dnga_v72_driver_known=false;
  check("missing driver input blocks",!dnga_v72_steer_candidate_ok(&s));

  dnga_v72_hooks.init(0);
  c=camera(true); c.data[7]^=0x1U;
  check("invalid factory camera checksum rejected",dnga_v72_hooks.rx(&c)==0 && !dnga_v72_cam_known);
  c=camera(false);
  check("camera disengagement accepted",dnga_v72_hooks.rx(&c)==1 && !dnga_v72_cam_engaged && !controls_allowed);
  CANPacket_t brake=msg(0xA1U,0,8);brake.data[0]=0x20;
  set_dummy_fresh_inputs();
  check("brake RX disarms",dnga_v72_hooks.rx(&brake)==1 && !controls_allowed);
  CANPacket_t gas=msg(0x277U,1,8);gas.data[2]=150;
  set_dummy_fresh_inputs();
  check("gas RX disarms",dnga_v72_hooks.rx(&gas)==1 && !controls_allowed);
  CANPacket_t driver=msg(0xA4U,0,8);driver.data[2]=7;driver.data[3]=0x80;
  set_dummy_fresh_inputs();
  check("driver torque RX disarms",dnga_v72_hooks.rx(&driver)==1 && !controls_allowed);

  dnga_v6_stocklong_bench_hooks.init(0);
  check("V6-derived mode initializes disarmed", !controls_allowed);
  CANPacket_t wheel=msg(0x1A0U,0,8);
  wheel.data[2]=1U;
  check("V6-derived wheel-speed observation", dnga_v6_stocklong_bench_hooks.rx(&wheel)==1 &&
    dnga_v6_stocklong_wheelspeed_known && dnga_v6_stocklong_wheelspeed_raw==1U);
  wheel.len=2;
  dnga_v6_stocklong_bench_hooks.rx(&wheel);
  check("truncated wheel-speed invalidates observation", !dnga_v6_stocklong_wheelspeed_known);
  wheel.len=8; wheel.bus=1;
  dnga_v6_stocklong_bench_hooks.rx(&wheel);
  check("wrong bus cannot establish wheel-speed observation", !dnga_v6_stocklong_wheelspeed_known);
  check("wheel-speed observation never authorizes controls", !controls_allowed);
  const uint32_t v6_addrs[]={464U,625U,627U,628U};
  for (unsigned int i=0; i<sizeof(v6_addrs)/sizeof(v6_addrs[0]); i++) {
    CANPacket_t m=msg(v6_addrs[i],0,8);
    check("V6 host allowlist not inherited",dnga_v6_stocklong_bench_hooks.tx(&m)==0);
    m.bus=2;
    check("V6 camera blocklist not inherited",dnga_v6_stocklong_bench_hooks.fwd(2,&m)==0);
  }
  check("V6-derived mode LIN denied",dnga_v6_stocklong_bench_hooks.tx_lin(0,NULL,0)==0);
  check("V6-derived mode reverse forwarding",dnga_v6_stocklong_bench_hooks.fwd(0,&wheel)==2);
  check("V6-derived mode bus1 not forwarded",dnga_v6_stocklong_bench_hooks.fwd(1,&wheel)==-1);
  // Authorization contract on synthetic independently verified observations.
  DngaAuthState auth={0};
  DngaAuthInputs in={.inputs_verified=true,.inputs_fresh=true,.ecu_engaged=true,
                     .physical_request=true};
  check("auth startup with held request is denied",!dnga_auth_step(&auth,in));
  in.physical_request=false;
  check("auth release alone does not arm",!dnga_auth_step(&auth,in));
  in.physical_request=true;
  check("auth press alone does not arm",!dnga_auth_step(&auth,in));
  in.physical_request=false;
  check("auth fresh press-release arms policy",dnga_auth_step(&auth,in));
  check("auth healthy state stays armed",dnga_auth_step(&auth,in));
  const char *fault_labels[]={"unverified inputs","stale inputs","ECU disengage","cancel","brake","gas","driver override","fault"};
  for (unsigned int i=0;i<8U;i++) {
    auth=(DngaAuthState){0};
    in=(DngaAuthInputs){.inputs_verified=true,.inputs_fresh=true,.ecu_engaged=true};
    dnga_auth_step(&auth,in);
    in.physical_request=true; dnga_auth_step(&auth,in);
    in.physical_request=false; dnga_auth_step(&auth,in);
    DngaAuthInputs bad=in;
    switch(i) {
      case 0: bad.inputs_verified=false; break;
      case 1: bad.inputs_fresh=false; break;
      case 2: bad.ecu_engaged=false; break;
      case 3: bad.cancel=true; break;
      case 4: bad.brake=true; break;
      case 5: bad.gas=true; break;
      case 6: bad.driver_override=true; break;
      default: bad.fault=true; break;
    }
    check(fault_labels[i],!dnga_auth_step(&auth,bad));
    in.physical_request=true;
    check("no automatic rearm with held request",!dnga_auth_step(&auth,in));
    in.physical_request=false;
    check("release after fault does not arm",!dnga_auth_step(&auth,in));
    in.physical_request=true; dnga_auth_step(&auth,in);
    in.physical_request=false;
    check("fresh explicit request after fault rearms policy",dnga_auth_step(&auth,in));
  }
  // Timing from real SET/camera-request transitions. ECU ACK below is
  // a SYNTHETIC input; the logs did not establish such an independent ACK.
  const uint32_t observed_delays[]={60U,100U};
  for (unsigned int i=0;i<2U;i++) {
    auth=(DngaAuthState){0};
    in=(DngaAuthInputs){.inputs_verified=true,.inputs_fresh=true,.now_ms=1000U};
    check("delayed ACK: idle disarmed",!dnga_auth_step(&auth,in));
    in.physical_request=true; in.now_ms+=100U;
    check("delayed ACK: press disarmed",!dnga_auth_step(&auth,in));
    in.physical_request=false; in.now_ms+=200U;
    check("delayed ACK: release pending",!dnga_auth_step(&auth,in) && auth.pending_ack);
    in.now_ms+=observed_delays[i];
    check("camera request timing alone cannot arm",!dnga_auth_step(&auth,in));
    in.ecu_engaged=true;
    check("synthetic verified ACK inside window arms",dnga_auth_step(&auth,in));
    in.ecu_engaged=false;
    check("verified ACK loss disarms",!dnga_auth_step(&auth,in));
  }
  for (unsigned int i=0;i<5U;i++) {
    auth=(DngaAuthState){0};
    in=(DngaAuthInputs){.inputs_verified=true,.inputs_fresh=true,.now_ms=1000U};
    dnga_auth_step(&auth,in);
    in.physical_request=true; dnga_auth_step(&auth,in);
    in.physical_request=false; dnga_auth_step(&auth,in);
    DngaAuthInputs interrupted=in;
    switch(i) {
      case 0: interrupted.now_ms+=501U; interrupted.ecu_engaged=true; break;
      case 1: interrupted.cancel=true; break;
      case 2: interrupted.brake=true; break;
      case 3: interrupted.inputs_fresh=false; break;
      default: interrupted.physical_request=true; break;
    }
    check("pending ACK timeout/override/new press clears authorization",
          !dnga_auth_step(&auth,interrupted) && !auth.pending_ack);
    in.now_ms+=600U; in.ecu_engaged=true;
    check("late ACK alone cannot arm",!dnga_auth_step(&auth,in));
  }

  // Real encoder fixtures supplied by the OnePlus SSH transcript.
  const uint8_t actual[][8]={
    {0x00,0x00,0x60,0x40,0,0,0,0x79},
    {0xff,0x61,0x60,0x40,0,0,0,0xd9},
    {0xfe,0xc2,0x60,0x40,0,0,0,0x39},
    {0xff,0x63,0x60,0x40,0,0,0,0xdb},
    {0x00,0x04,0x60,0x40,0,0,0,0x7d},
    {0x00,0xa5,0x60,0x40,0,0,0,0x1e},
    {0x00,0x06,0x60,0x40,0,0,0,0x7f},
  };
  const int expected[]={0,-5,-10,-5,0,5,0};
  set_dummy_fresh_inputs();
  for (unsigned int i=0;i<7U;i++) {
    CANPacket_t m=msg(0x1D0U,0,8);
    memcpy(m.data,actual[i],8U);
    check("actual encoder checksum and signed torque",dnga_v72_steer_checksum_ok(&m) &&
      dnga_v72_decode_steer(&m)==expected[i]);
    check("actual encoder candidate passes synthetic bounds",dnga_v72_steer_candidate_ok(&m));
    check("actual encoder fixture still blocked by firmware",dnga_v6_stocklong_bench_hooks.tx(&m)==0);
  }
  printf("V72_NATIVE_TESTS=%d FAILURES=%d TX_LOCKED=YES\n",count,failed);
  return failed==0?0:1;
}
