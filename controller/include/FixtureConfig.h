#pragma once
// Build-time fixture declarations, not input measurements or hardware bypasses.
#ifndef FIXTURE_HALL_MASK
#define FIXTURE_HALL_MASK 63
#endif
#ifndef FIXTURE_ESTOP_PRESENT
#define FIXTURE_ESTOP_PRESENT 1
#endif
#if FIXTURE_HALL_MASK < 0 || FIXTURE_HALL_MASK > 63
#error FIXTURE_HALL_MASK must be a six-bit mask
#endif
#if FIXTURE_ESTOP_PRESENT != 0 && FIXTURE_ESTOP_PRESENT != 1
#error FIXTURE_ESTOP_PRESENT must be 0 or 1
#endif
namespace controller {
template<class Reply> inline void fixture_config_reply(Reply reply) {
#if defined(R14_BOARD_IO) && R14_BOARD_IO
    const int hardware_estop = 1, all_torque = 1, motion_locked = 1;
#else
    // -1 means not established by this board profile; never claim no interlock.
    const int hardware_estop = -1, all_torque = -1, motion_locked = -1;
#endif
#if defined(R14_AXIS0_COMMISSION)
    // One reply is at most 255 characters on the wire (serial_printf); hz_max=100, which no host
    // reads, gave its place to the rev 10 engagement keys; hall_required=0 and normal_motion_locked=1
    // (no reader either: the FIXTURE line below carries hall_mask and motion_locked) gave theirs
    // to the rev 11 cue keys.
    // pose_rate_max is the compile-time hard limit (r14::PoseTune::kRateCeiling); the working
    // maximum is read with COM:RATEMAX?. No room is left for a build key (it would make 256):
    // COM:BUILD? carries it.
    reply("COM_CONFIG:rev=11,axis_mask=1,required_drive_mask=63,move_cap=350,window=500,heartbeat_ms=250,track_mask_max=63,track_window=10500,track_rate_max=20000,pose_rate_max=250000,engage=1,in_ms=3000,out_ms=3000,gap_ms=100,cue=1,cue_hz=100,cue_skip_max=10\r\n");
#endif
    reply("FIXTURE:rev=1,hall_mask=%d,estop_present=%d,hw_estop=%d,hw_all_torque=%d,motion_locked=%d\r\n",
          FIXTURE_HALL_MASK, FIXTURE_ESTOP_PRESENT, hardware_estop, all_torque, motion_locked);
}
}
