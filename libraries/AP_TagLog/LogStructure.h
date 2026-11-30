#pragma once

#include <AP_Logger/LogStructure.h>
#include "AP_TagLog_config.h"

#if AP_TAGLOG_ENABLED

// In packet type order: AP_TagLog derives the id from the type. They start
// above the ids Replay and AP_Logger::Write() hand out downwards from
// REPLAY_LOG_NEW_MSG_MAX, which static ids placed there would use up.
#define LOG_IDS_FROM_TAGLOG \
    LOG_TGEP_MSG = REPLAY_LOG_NEW_MSG_MAX + 1, \
    LOG_TGNT_MSG, \
    LOG_TGRS_MSG, \
    LOG_TGAM_MSG, \
    LOG_TGLN_MSG, \
    LOG_TGTK_MSG, \
    LOG_TGTH_MSG, \
    LOG_TGRD_MSG, \
    LOG_TGLK_MSG, \
    LOG_TGST_MSG, \
    LOG_TGEV_MSG, \
    LOG_TGMS_MSG, \
    LOG_TGFD_MSG, \
    LOG_TGAN_MSG, \
    LOG_TGFC_MSG,

// The TG* records other than TGFC are the RTLS tag's packets copied verbatim
// after the header (and TimeUS where the record has one), so they have no
// struct. AxioStack contracts/rtls-tag-fc-log.md defines them; the
// descriptions below are its own, shortened.

// @LoggerMessage: TGEP
// @Description: RTLS tag: one per ranging epoch the tag's rt lane consumed
// @Field: TimeUS: Time since system startup when the frame was handled
// @Field: TUS: Tag time the notification arrived; VISP.RTimeUS of the fix it produced
// @Field: Blk: Ranging block index
// @Field: Ses: Session generation, low 8 bits
// @Field: N: Anchor messages in the epoch
// @Field: Out: 0 solved and fed, 1 solver result rejected, 2 deferred, 3 not due, 4 previous session, 5 mixed rounds, 6 no initiator message, 7 geometry refused
// @Field: Use: Anchors that contributed, bit per anchor row
// @Field: NL: Anchors the chip flagged NLOS, bit per anchor row
// @Field: Ovt: Anchors the solver is outvoting, bit per anchor row
// @Field: Qus: Wait between arrival and the rt lane taking the epoch
// @Field: Sus: Solver time, 65535 = that or more, 0 when no solve ran
// @Field: It: Solver iterations
// @Field: Res: Residual RMS, 65535 = that or more
// @Field: Clk: Tag clock rate against the cluster, ppb
// @Field: Rst: Reset counter sent with the fix

// @LoggerMessage: TGNT
// @Description: RTLS tag: one per ranging notification that produced no epoch
// @Field: TimeUS: Time since system startup when the frame was handled
// @Field: TUS: Tag time the notification arrived
// @Field: Blk: Ranging block index as the chip reported it, 0 when Why is 2
// @Field: Why: 1 lost round, 2 refused before parsing, 3 epoch queue full, 4 nothing usable
// @Field: N: Measurements in the notification, 0 when Why is 2

// @LoggerMessage: TGRS
// @Description: RTLS tag: RSSI per anchor row for one epoch
// @Field: TimeUS: Time since system startup when the frame was handled
// @Field: Blk: Ranging block index (joins TGEP)
// @Field: R0: Anchor row 0, chip RSSI of its first message, -dBm in 0.5 dB steps, 0 = none
// @Field: R1: Anchor row 1
// @Field: R2: Anchor row 2
// @Field: R3: Anchor row 3
// @Field: R4: Anchor row 4
// @Field: R5: Anchor row 5
// @Field: R6: Anchor row 6
// @Field: R7: Anchor row 7

// @LoggerMessage: TGAM
// @Description: RTLS tag: one per received anchor message as the chip reported it; it follows the TGEP of its epoch
// @Field: Blk: Ranging block index (joins TGEP)
// @Field: Mac: Anchor short address
// @Field: Fl: Bits 0-1 message type (1 poll, 2 response, 3 final), bit 2 NLOS, bit 3 location advertised
// @Field: RSSI: -dBm in 0.5 dB steps, 0 = none
// @Field: Az: AoA azimuth, Q9.7 degrees
// @Field: AzF: Azimuth figure of merit, 0 = invalid
// @Field: El: AoA elevation, Q9.7 degrees
// @Field: ElF: Elevation figure of merit, 0 = invalid
// @Field: Tx: TX timestamp, ticks of 15.65 ps, cluster time
// @Field: Rx: RX timestamp, ticks, tag radio clock
// @Field: CfA: Anchor carrier frequency offset, 1024 per ppm
// @Field: Cfo: Carrier frequency offset, 1024 per ppm
// @Field: RtI: Initiator reply time, ticks
// @Field: RtR: Responder reply time, ticks
// @Field: Tof: Initiator-responder time of flight, ticks, 65535 = invalid

// @LoggerMessage: TGLN
// @Description: RTLS tag: one per executor lane
// @Field: TimeUS: Time since system startup when the frame was handled
// @Field: L: Lane index
// @Field: Name: Lane name
// @Field: GapB: Longest gap between pass starts since boot
// @Field: Ovl: Overloaded passes since boot
// @Field: LGp: Gaps of 250 ms or more since boot
// @Field: Stl: Gaps of 2 s or more since boot

// @LoggerMessage: TGTK
// @Description: RTLS tag: one per scheduled task
// @Field: TimeUS: Time since system startup when the frame was handled
// @Field: L: Lane index
// @Field: T: Task index within the lane
// @Field: Name: Task name
// @Field: Run: Runs since boot
// @Field: Ovr: Runs past the advisory budget
// @Field: Max: Longest run
// @Field: Avg: Mean run since boot
// @Field: Slp: Runs that started a period or more late
// @Field: Late: Worst lateness

// @LoggerMessage: TGTH
// @Description: RTLS tag: one per thread
// @Field: TimeUS: Time since system startup when the frame was handled
// @Field: Id: Thread index, stable within a boot
// @Field: Name: Thread name
// @Field: Pri: Priority (lower is stronger)
// @Field: CPU: Share of the CPU since the previous TGTH of this thread
// @Field: Stk: Stack bytes never used, 65535 = not sampled

// @LoggerMessage: TGRD
// @Description: RTLS tag: radio and estimator counters since boot
// @Field: TimeUS: Time since system startup when the frame was handled
// @Field: Ntf: Ranging notifications
// @Field: Ep: Epochs handed to the rt lane
// @Field: Lost: Lost rounds
// @Field: Drp: Epochs dropped on a full queue
// @Field: Rej: Notifications rejected
// @Field: Rst: Radio restarts
// @Field: FSt: Failed radio starts
// @Field: Flt: Last radio fault: 0 none, 1 firmware crash, 2 session stopped, 3 silence, 4 start failed
// @Field: Sol: Accepted solves
// @Field: SRj: Rejected solves
// @Field: Dfr: Epochs deferred without a solve
// @Field: Mix: Epochs dropped for mixing rounds
// @Field: Stale: Responder rows with a stale reply time
// @Field: DRw: Rows dropped at construction

// @LoggerMessage: TGLK
// @Description: RTLS tag: one per MAVLink link to the flight controller
// @Field: TimeUS: Time since system startup when the frame was handled
// @Field: L: 0 vehicle (bridge) link, 1 position link
// @Field: RxM: Messages received
// @Field: TxM: Messages sent
// @Field: Crc: Frames with a bad checksum
// @Field: Par: Parse errors
// @Field: DSn: Sends dropped
// @Field: RxD: Received bytes lost to a full ring
// @Field: Ovr: Receiver overruns
// @Field: Rin: Receiver resets

// @LoggerMessage: TGST
// @Description: RTLS tag: the telemetry stream's own state and the tag's boot
// @Field: TimeUS: Time since system startup when the frame was handled
// @Field: TMS: Tag uptime; a value that goes back is a reboot
// @Field: Lvl: Level in effect: 1 always-on, 2 full
// @Field: Bld: Tag firmware build id
// @Field: Boot: Boots counted by the retained boot record
// @Field: Rsn: Reset cause bits of this boot, 0 when unknown
// @Field: Frm: Frames sent since boot
// @Field: Byt: Frame data bytes sent since boot
// @Field: DEp: Epoch records dropped on a full queue
// @Field: DNt: No-epoch notification records dropped
// @Field: DEv: Events dropped
// @Field: DMs: Text lines dropped
// @Field: DTx: Frames dropped because the UART had no room

// @LoggerMessage: TGEV
// @Description: RTLS tag: an event
// @Field: TimeUS: Time since system startup when the frame was handled
// @Field: TMS: Tag uptime
// @Field: Ev: 1 lane gap of 250 ms or more (A lane, B gap in ms, S the entry that filled it), 2 radio restart (A fault as TGRD.Flt, B 1 started or 0 failed)
// @Field: A: First argument
// @Field: B: Second argument
// @Field: S: Short text

// @LoggerMessage: TGMS
// @Description: RTLS tag: a log line of warning or error level
// @Field: TimeUS: Time since system startup when the frame was handled
// @Field: TMS: Tag uptime
// @Field: Lv: 1 error, 2 warning
// @Field: Msg: Text, cut at 64 bytes

// @LoggerMessage: TGFD
// @Description: RTLS tag: the position feed to the flight controller, counters since boot
// @Field: TimeUS: Time since system startup when the frame was handled
// @Field: Sent: Fixes sent on the position link
// @Field: EDr: Fixes dropped on a full queue between the rt and feed lanes
// @Field: LatN: Fixes in the latency sum
// @Field: LatS: Sum of notification-to-send latency
// @Field: LatM: Worst notification-to-send latency

// @LoggerMessage: TGAN
// @Description: RTLS tag: one per anchor table row in use
// @Field: TimeUS: Time since system startup when the frame was handled
// @Field: R: Anchor row: the bit in TGEP masks, the column in TGRS
// @Field: Mac: Anchor short address
// @Field: Srv: Survey the tag follows, 0 = none
// @Field: N: Anchor position the solver uses, north
// @Field: E: East
// @Field: D: Down

// @LoggerMessage: TGFC
// @Description: RTLS tag telemetry frames this flight controller received, once a second while frames arrive
// @Field: TimeUS: Time since system startup
// @Field: Frm: Frames accepted since boot
// @Field: Seq: Sequence of the last accepted frame
// @Field: Bad: Frames or packets refused
// @Field: Unk: Packets of an unknown type skipped
struct PACKED log_TGFC {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    uint32_t frames;
    uint16_t sequence;
    uint32_t bad;
    uint32_t unknown;
};

#define TAGLOG_RECORD_LEN(time_us, payload) (LOG_PACKET_HEADER_LEN + ((time_us) ? sizeof(uint64_t) : 0) + (payload))

#define LOG_STRUCTURE_FROM_TAGLOG \
    { LOG_TGEP_MSG, TAGLOG_RECORD_LEN(true, 30), \
      "TGEP", "QQHBBBBBBIHBHiB", "TimeUS,TUS,Blk,Ses,N,Out,Use,NL,Ovt,Qus,Sus,It,Res,Clk,Rst", "ss-------ss-m--", "FF-------FF-C--" }, \
    { LOG_TGNT_MSG, TAGLOG_RECORD_LEN(true, 12), \
      "TGNT", "QQHBB", "TimeUS,TUS,Blk,Why,N", "ss---", "FF---" }, \
    { LOG_TGRS_MSG, TAGLOG_RECORD_LEN(true, 10), \
      "TGRS", "QHBBBBBBBB", "TimeUS,Blk,R0,R1,R2,R3,R4,R5,R6,R7", "s---------", "F---------" }, \
    { LOG_TGAM_MSG, TAGLOG_RECORD_LEN(false, 42), \
      "TGAM", "HHBBhBhBQQhhIIH", "Blk,Mac,Fl,RSSI,Az,AzF,El,ElF,Tx,Rx,CfA,Cfo,RtI,RtR,Tof", "-#-------------", "---------------" }, \
    { LOG_TGLN_MSG, TAGLOG_RECORD_LEN(true, 21), \
      "TGLN", "QBnIIII", "TimeUS,L,Name,GapB,Ovl,LGp,Stl", "s#-s---", "F--C---" }, \
    { LOG_TGTK_MSG, TAGLOG_RECORD_LEN(true, 40), \
      "TGTK", "QBBNIIIIIH", "TimeUS,L,T,Name,Run,Ovr,Max,Avg,Slp,Late", "s-----ss-s", "F-----FF-C" }, \
    { LOG_TGTH_MSG, TAGLOG_RECORD_LEN(true, 22), \
      "TGTH", "QBNbHH", "TimeUS,Id,Name,Pri,CPU,Stk", "s#--%b", "F---A0" }, \
    { LOG_TGRD_MSG, TAGLOG_RECORD_LEN(true, 49), \
      "TGRD", "QIIIIIHHBIIIIII", "TimeUS,Ntf,Ep,Lost,Drp,Rej,Rst,FSt,Flt,Sol,SRj,Dfr,Mix,Stale,DRw", "s--------------", "F--------------" }, \
    { LOG_TGLK_MSG, TAGLOG_RECORD_LEN(true, 33), \
      "TGLK", "QBIIIIIIII", "TimeUS,L,RxM,TxM,Crc,Par,DSn,RxD,Ovr,Rin", "s#--------", "F---------" }, \
    { LOG_TGST_MSG, TAGLOG_RECORD_LEN(true, 55), \
      "TGST", "QIBNHIIIIIIII", "TimeUS,TMS,Lvl,Bld,Boot,Rsn,Frm,Byt,DEp,DNt,DEv,DMs,DTx", "ss-----b-----", "FC-----0-----" }, \
    { LOG_TGEV_MSG, TAGLOG_RECORD_LEN(true, 29), \
      "TGEV", "QIBiiN", "TimeUS,TMS,Ev,A,B,S", "ss----", "FC----" }, \
    { LOG_TGMS_MSG, TAGLOG_RECORD_LEN(true, 69), \
      "TGMS", "QIBZ", "TimeUS,TMS,Lv,Msg", "ss--", "FC--" }, \
    { LOG_TGFD_MSG, TAGLOG_RECORD_LEN(true, 18), \
      "TGFD", "QIIIIH", "TimeUS,Sent,EDr,LatN,LatS,LatM", "s---ss", "F---CC" }, \
    { LOG_TGAN_MSG, TAGLOG_RECORD_LEN(true, 17), \
      "TGAN", "QBHHfff", "TimeUS,R,Mac,Srv,N,E,D", "s#--mmm", "F---000" }, \
    { LOG_TGFC_MSG, sizeof(log_TGFC), \
      "TGFC", "QIHII", "TimeUS,Frm,Seq,Bad,Unk", "s----", "F----" },

#else
#define LOG_IDS_FROM_TAGLOG
#define LOG_STRUCTURE_FROM_TAGLOG
#endif  // AP_TAGLOG_ENABLED
