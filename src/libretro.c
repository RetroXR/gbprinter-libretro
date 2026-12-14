/* A Game Boy Printer as a libretro core.
 *
 * There is no CPU here and no game. The printer is a peripheral on the far end
 * of a Game Boy link cable, and the cable is the frontend's link bus
 * (RETRO_ENVIRONMENT_GET_LINK_INTERFACE): this core joins the "gb-sio" wire
 * that gambatte and mGBA already speak to each other, and answers the Game Boy
 * the way a printer would. Neither Game Boy core knows or needs to know that the
 * machine on the other end of its cable is not another Game Boy.
 *
 * What it shows is the paper: the video frame is the strip hanging out of the
 * slot, one row per dot line, oldest at the top. A frontend that wants the paper
 * draws the frame on it; one that does not can ignore it. One that keeps the
 * strip itself can ask for a window of it instead (OPT_FRAMES).
 *
 * Its two buttons are input, so that a netplay session replays them like any
 * other press:
 *
 *   A    FEED: runs the motor while held, feeding blank paper.
 *   B    TEAR: on the press, tears off the oldest LX lines of the strip (left
 *        stick X, as a plain count), or all of it when LX is 0. A frontend that
 *        captured the strip to keep what was torn says how much it captured, so
 *        a line burned between its look and the press is never thrown away.
 *        Or, with LY above 0, where the strip it captured ended (OPT_FRAMES).
 */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include <libretro.h>

#include "printer.h"
#include "sound.h"

#define CORE_NAME    "GB Printer"
#define CORE_VERSION "1.0.0"

/* ------------------------------------------------------------------------ */
/* The wire                                                                  */
/* ------------------------------------------------------------------------ */

/* What gambatte's and mGBA's Game Boy drivers call it, and must: peers whose
 * protocol ids differ are never joined. */
#define LINK_PROTOCOL RETRO_LINK_PROTOCOL_GB_SIO

/* Twice the Game Boy's 4.194304 MHz, as both Game Boy drivers count. */
#define LINK_CLOCK_RATE ((uint64_t)8388608)

static const struct retro_link_port_info link_port_0 = {
   0, LINK_PROTOCOL, "Link cable", LINK_CLOCK_RATE, 2, 0, 0
};
static const struct retro_link_port_info *const link_ports[] = { &link_port_0, NULL };

/* One Game Boy video frame, 70224 cycles, in link ticks. The printer runs
 * exactly one per retro_run so that its frames are the Game Boy's: a netplay
 * session steps every machine in a group one frame at a time, and a machine
 * whose frame was a different length of emulated time would drift on the bus
 * against its partner until one of them waited on the other for ever. */
#define FRAME_TICKS ((uint64_t)140448)

/* How the printer keeps time with a Game Boy on the wire.
 *
 * GRAIN is how far it asks to run between rendezvous, a quarter of a normal
 * transfer as the Game Boy drivers use. HORIZON is what it promises: nothing it
 * says lands before now + HORIZON. REPLY is how long after the clock that asked
 * for it the answer to the next byte lands.
 *
 * All three are 2048, and REPLY may not be more than HORIZON's worth past the
 * clock: a Game Boy Color in double speed -- Super Mario Bros. Deluxe -- takes a
 * byte in 4096 ticks, not 8192, and its clock reaches the printer a Game Boy
 * horizon (2048) after it started, so an answer has 2048 ticks to land. Promising
 * further ahead than that (4096 was tried, for netplay) made every answer late
 * and the game report Error 02.
 *
 * It is enough because the printer only ever publishes a horizon past a tick once
 * it has answered every clock up to that tick: the answer to a clock at t is sent
 * before the printer promises anything beyond t + 2048. */
#define LINK_GRAIN ((uint64_t)2048)
#define LINK_REPLY ((uint64_t)2048)
#define LINK_HORIZON ((uint64_t)2048)

#define LINK_REANNOUNCE_GRAINS 8
#define LINK_PENDING_MAX 16

/* Bus message, byte for byte what the Game Boy drivers send:
 * [0] type, [1] sender's bus index, [2] serial byte, [3] flags, [4..7] zero. */
enum { LS_STATE = 1, LS_CLOCK = 2 };
enum { LS_FLAG_ARMED = 1, LS_FLAG_FAST = 2 };
#define LS_MSG_SIZE 8

typedef struct pending_msg
{
   uint64_t tick;
   uint8_t type;
   uint8_t sb;
   uint8_t flags;
   uint8_t pad[5];
} pending_msg;

/* Everything about the wire that a savestate has to carry. The handle and the
 * interface are not in it: they belong to this process, not to the machine. */
typedef struct link_state
{
   uint64_t now;
   uint64_t reannounce_until;
   uint64_t promised;        /* the furthest horizon published */
   uint32_t pending_count;
   uint32_t peers;           /* machines on the wire, as this port last saw */
   uint8_t last_sb;
   uint8_t last_flags;
   uint8_t published;
   uint8_t self_id;          /* this port's index on the wire */
   uint8_t pad[4];
   pending_msg pending[LINK_PENDING_MAX];
} link_state;

static struct retro_link_interface link_iface;
static int link_have_iface;
static retro_link_port_t *link_handle;
static link_state wire;

/* ------------------------------------------------------------------------ */
/* Core state                                                                */
/* ------------------------------------------------------------------------ */

#define STATE_MAGIC 0x52504247u /* "GBPR" */

/* The picture the frontend was last given, and what decides the next. In the
 * savestate, so that the frames after a load show what they showed the first
 * time: the picture is the console's output, like its sound. */
typedef struct shown_state
{
   uint32_t any;           /* a picture has been given since the game loaded */
   uint32_t window;        /* it is a window frame (OPT_FRAMES) */
   uint32_t from, to;      /* its lines, numbered as printer.h's */
   uint32_t hdr_first;     /* a window's header: the strip when it was sent */
   uint32_t hdr_end;
   uint32_t serial;        /* strip_serial when it was sent */
   uint32_t frames_since;  /* frames since it was sent */
   uint32_t duped;         /* the last frame passed no picture */
   uint32_t win_first, win_end, win_sweep, win_hold;  /* the window sweep */
} shown_state;

typedef struct core_state
{
   uint32_t magic;
   uint32_t version;
   uint32_t size;
   uint8_t prev_tear;
   uint8_t pad[3];
   link_state wire;
   gbp_sound sound;
   gbp_printer printer;
   shown_state shown;
} core_state;

static gbp_printer printer;
static gbp_sound sound;
static int16_t sound_buf[550 * 2];
static uint8_t prev_tear;

static retro_environment_t environ_cb;
static retro_video_refresh_t video_cb;
static retro_audio_sample_t audio_cb;
static retro_audio_sample_batch_t audio_batch_cb;
static retro_input_poll_t input_poll_cb;
static retro_input_state_t input_state_cb;
static retro_log_printf_t log_cb;

static uint32_t framebuffer[GBP_STRIP_MAX * GBP_WIDTH];
/* The paper is sent at most every PRESENT_EVERY frames while it grows: a strip
 * of thousands of lines is megabytes a frame to upload, and two or three lines
 * at a time (a third of a millimeter) is not seen. A tear goes at once. A frame
 * with nothing new passes no picture (a dupe), but never two in a row: the
 * second gives the same picture again, so a frontend that keeps a picture only
 * over one dupe always has one. */
#define PRESENT_EVERY 4
static shown_state shown;
/* Set by a load: the frontend has no picture of the loaded state, so the next
 * dupe gives the picture instead. Changes nothing else. */
static int reshow;

/* How the paper is sent, the core option OPT_FRAMES. "whole": the strip, every
 * line of it, one row a line (at most GBP_STRIP_MAX). What every frontend got
 * before there was a choice, so one that never asks still does.
 *
 * "window": a frame that never changes size, WINDOW_LINES of the strip under
 * a header row, for a frontend that keeps the strip itself and so can show
 * one far longer (GBP_STRIP_LONG) for a few kilobytes a frame. The header's
 * pixels, each 24 bits of RGB:
 *
 *   0 WINDOW_MAGIC   1 WINDOW_FORMAT
 *   2 strip_first low 24 bits, 3 its high 8   (line numbers as printer.h's)
 *   4 strip_end low 24 bits,   5 its high 8
 *   6 the first line in the rows below, low 24, 7 its high 8
 *   8 how many rows below are lines
 *
 * and row 1 + k is that first line + k, grey in R, G and B. The newest lines
 * go whenever the strip changes; once it stops, older windows follow back to
 * the oldest line still kept, each held SWEEP_HOLD frames, so a frontend that
 * missed frames (one that only shows the latest, and looks at least every
 * SWEEP_HOLD frames) has every line again a moment later. A frontend that
 * keeps lines by number throws away nothing it has: the same number is the
 * same line. TEAR then says where the frontend's strip ended (LY, see
 * retro_run) rather than how long it was. */
#define OPT_FRAMES "gbprinter_paper_frames"
#define WINDOW_LINES 128
#define SWEEP_HOLD 4
#define WINDOW_MAGIC 0x475042u
#define WINDOW_FORMAT 1u
#define TEAR_MOD 32767u
static int window_frames;

static void log_msg(enum retro_log_level level, const char *fmt, ...)
{
   char buf[512];
   va_list ap;
   va_start(ap, fmt);
   vsnprintf(buf, sizeof(buf), fmt, ap);
   va_end(ap);
   if (log_cb)
      log_cb(level, "[GB Printer] %s", buf);
}

/* ------------------------------------------------------------------------ */
/* Link                                                                      */
/* ------------------------------------------------------------------------ */

/* Publish where the printer stands and what it promises, and ask to run to
 * `request`. The promise is never lowered. */
static uint64_t link_advance(uint64_t request, uint32_t *wake)
{
   uint64_t safe = wire.now + LINK_HORIZON;
   if (safe > wire.promised)
      wire.promised = safe;
   return link_iface.advance(link_handle, wire.now, wire.promised, request, wake);
}

static void link_send(uint64_t tick, uint8_t type, uint8_t sb, uint8_t flags)
{
   uint8_t msg[LS_MSG_SIZE];

   /* Never inside a promise already made: a peer may have run up to it. */
   if (tick < wire.promised)
      tick = wire.promised;

   memset(msg, 0, sizeof(msg));
   msg[0] = type;
   msg[1] = wire.self_id;
   msg[2] = sb;
   msg[3] = flags;
   link_iface.send_msg(link_handle, tick, RETRO_LINK_BROADCAST, msg, sizeof(msg));
}

/* Say what is in the shift register: always armed, always the reply to the
 * next byte. A printer is never the end that drives the clock, so unlike a
 * Game Boy it has no moment at which it is not waiting to be clocked. */
static void link_publish(uint64_t at)
{
   uint8_t sb = gbp_reply(&printer);
   uint8_t flags = LS_FLAG_ARMED;

   if (!link_handle || wire.peers < 2)
      return;
   if (wire.published && wire.last_sb == sb && wire.last_flags == flags)
      return;

   wire.last_sb = sb;
   wire.last_flags = flags;
   wire.published = 1;
   link_send(at + LINK_REPLY, LS_STATE, sb, flags);
}

/* Membership changes only at a frame edge, so this runs once a frame, after
 * the frame-start advance. What it sees is kept in the savestate. */
static void link_refresh_peers(void)
{
   uint32_t was = wire.peers;
   unsigned count = 0;
   int id;

   if (!link_handle)
      return;

   id = link_iface.peers(link_handle, &count);
   if (id < 0 || count > 2)
   {
      /* A Game Boy cable joins two. Carrying a third machine's bytes would be a
       * transfer no real cable makes, so the printer goes quiet, exactly as the
       * Game Boy drivers do. */
      wire.self_id = 0;
      wire.peers = 0;
   }
   else
   {
      wire.self_id = (uint8_t)id;
      wire.peers = count;
   }

   if (wire.peers != was)
   {
      /* A cable moved: forget anything in flight and say who we are again for a
       * while. A deadline on this machine's own clock, so every replay decides
       * the same. */
      wire.pending_count = 0;
      wire.published = 0;
      wire.reannounce_until = wire.now + LINK_REANNOUNCE_GRAINS * LINK_GRAIN;
      log_msg(RETRO_LOG_INFO, "%u machine(s) on the wire, this one is %d\n", wire.peers, wire.self_id);
   }
}

/* Take every message the last grant made receivable. Each lands before that
 * grant, and is applied at its landing tick by link_run_to. */
static void link_pump(void)
{
   uint8_t buf[64];
   uint64_t tick;
   unsigned from;
   size_t len = sizeof(buf);

   for (;;)
   {
      if (!link_iface.recv_msg(link_handle, &tick, &from, buf, &len))
      {
         if (len == 0)
            break;
         /* Too long for any gb-sio message: throw it away. */
         link_iface.recv_msg(link_handle, NULL, NULL, NULL, NULL);
         len = sizeof(buf);
         continue;
      }
      if (len == LS_MSG_SIZE && buf[0] == LS_CLOCK && wire.peers >= 2)
      {
         /* Only clocks matter: what the Game Boy holds in ITS register is read
          * by nobody here. */
         if (wire.pending_count < LINK_PENDING_MAX)
         {
            pending_msg *m = &wire.pending[wire.pending_count++];
            memset(m, 0, sizeof(*m));
            m->tick = tick;
            m->type = buf[0];
            m->sb = buf[2];
            m->flags = buf[3];
         }
         else
            log_msg(RETRO_LOG_WARN, "inbox full, dropping a clock the horizon should have made impossible\n");
      }
      len = sizeof(buf);
   }
}

/* Run the printer to `tick`, taking every clock that lands at or before it at
 * its own tick. Each byte is handed to the printer, and the answer to the next
 * one is published a horizon after the clock that asked for it.
 *
 * A clock landing at t is received only once a grant passes t, and the promise
 * that grant was asked under is at most the printer's tick then plus a horizon,
 * which is no later than t + LINK_REPLY: the answer is never stamped inside a
 * promise already made. */
static void link_run_to(uint64_t tick, int feed)
{
   while (wire.pending_count > 0 && wire.pending[0].tick <= tick)
   {
      pending_msg m = wire.pending[0];
      memmove(&wire.pending[0], &wire.pending[1], sizeof(pending_msg) * (wire.pending_count - 1));
      wire.pending_count--;

      if (m.tick > wire.now)
         wire.now = m.tick;
      gbp_run(&printer, wire.now, feed);

      if (wire.peers >= 2)
      {
         gbp_receive(&printer, m.sb, wire.now);
         link_publish(wire.now);
      }
   }

   if (tick > wire.now)
      wire.now = tick;
   gbp_run(&printer, wire.now, feed);
}

/* One retro_run: exactly FRAME_TICKS on the port's clock, attached or not.
 * The frame-start advance comes before anything else on the port, and the
 * frame-end publish (local = request = the frame's end) before returning. */
static void link_frame(int feed)
{
   uint64_t end = wire.now + FRAME_TICKS;

   if (!link_handle)
   {
      wire.now = end;
      gbp_run(&printer, wire.now, feed);
      return;
   }

   link_advance(wire.now, NULL);
   link_refresh_peers();
   link_pump();

   while (wire.now < end)
   {
      uint64_t want;
      uint64_t grant;

      if (wire.peers >= 2 && wire.now < wire.reannounce_until)
         wire.published = 0;
      link_publish(wire.now);

      /* Within the promise (now + LINK_HORIZON) and the frame's end. */
      want = wire.now + LINK_GRAIN;
      if (want > end)
         want = end;

      grant = link_advance(want, NULL);
      link_pump();

      if (grant == RETRO_LINK_UNBOUNDED || grant > want)
         grant = want;
      link_run_to(grant, feed);
   }

   link_advance(end, NULL);
   link_pump();
}

static void link_attach(void)
{
   if (!link_have_iface || link_handle)
      return;
   link_handle = link_iface.attach(0, LINK_PROTOCOL, LINK_CLOCK_RATE);
   if (!link_handle)
   {
      log_msg(RETRO_LOG_WARN, "the frontend refused link port 0\n");
      return;
   }
   log_msg(RETRO_LOG_INFO, "attached to %s\n", LINK_PROTOCOL);
}

static void link_detach(void)
{
   if (!link_handle)
      return;
   link_iface.detach(link_handle);
   link_handle = NULL;
}

/* ------------------------------------------------------------------------ */
/* Video                                                                     */
/* ------------------------------------------------------------------------ */

/* Draw the picture `shown` describes and give it to the frontend. */
static void show(void)
{
   unsigned rows = shown.to - shown.from, y, x;

   if (shown.window)
   {
      uint32_t *hdr = framebuffer;
      memset(hdr, 0, GBP_WIDTH * sizeof(uint32_t));
      hdr[0] = WINDOW_MAGIC;
      hdr[1] = WINDOW_FORMAT;
      hdr[2] = shown.hdr_first & 0xFFFFFFu;
      hdr[3] = shown.hdr_first >> 24;
      hdr[4] = shown.hdr_end & 0xFFFFFFu;
      hdr[5] = shown.hdr_end >> 24;
      hdr[6] = shown.from & 0xFFFFFFu;
      hdr[7] = shown.from >> 24;
      hdr[8] = rows;
      for (y = 0; y < WINDOW_LINES; y++)
      {
         uint32_t *dst = framebuffer + (size_t)(1 + y) * GBP_WIDTH;
         const uint8_t *src = y < rows ? gbp_line(&printer, shown.from + y) : NULL;
         for (x = 0; x < GBP_WIDTH; x++)
         {
            uint32_t g = src ? src[x] : 0xFF;
            dst[x] = (g << 16) | (g << 8) | g;
         }
      }
      video_cb(framebuffer, GBP_WIDTH, 1 + WINDOW_LINES, GBP_WIDTH * sizeof(uint32_t));
      return;
   }

   if (rows == 0)
   {
      /* No paper out. A 1x1 frame says so unmistakably: a strip, however short,
       * is always 160 dots wide. */
      framebuffer[0] = 0x00FFFFFFu;
      video_cb(framebuffer, 1, 1, sizeof(uint32_t));
      return;
   }

   for (y = 0; y < rows; y++)
   {
      const uint8_t *src = gbp_line(&printer, shown.from + y);
      uint32_t *dst = framebuffer + (size_t)y * GBP_WIDTH;
      for (x = 0; x < GBP_WIDTH; x++)
      {
         uint32_t g = src[x];
         dst[x] = (g << 16) | (g << 8) | g;
      }
   }
   video_cb(framebuffer, GBP_WIDTH, rows, GBP_WIDTH * sizeof(uint32_t));
}

/* Give a new picture: lines [from, to). */
static void show_new(int window, uint32_t from, uint32_t to)
{
   shown.any = 1;
   shown.window = (uint32_t)window;
   shown.from = from;
   shown.to = to;
   shown.hdr_first = printer.strip_first;
   shown.hdr_end = printer.strip_end;
   shown.serial = printer.strip_serial;
   shown.frames_since = 0;
   shown.duped = 0;
   show();
}

/* Nothing new: a dupe, or the same picture again after one. */
static void show_dupe(void)
{
   if (shown.duped || reshow)
      show();
   else if (shown.window)
      video_cb(NULL, GBP_WIDTH, 1 + WINDOW_LINES, GBP_WIDTH * sizeof(uint32_t));
   else
      video_cb(NULL, shown.to > shown.from ? GBP_WIDTH : 1, shown.to > shown.from ? shown.to - shown.from : 1,
         GBP_WIDTH * sizeof(uint32_t));
   shown.duped = !shown.duped;
}

static void present_window(void)
{
   uint32_t first = printer.strip_first, end = printer.strip_end;
   /* The oldest line still here to send. */
   uint32_t floor = end - first > GBP_RING ? end - GBP_RING : first;

   if (!shown.any || !shown.window || first != shown.win_first || end != shown.win_end)
   {
      uint32_t from = end - floor > WINDOW_LINES ? end - WINDOW_LINES : floor;
      shown.win_first = first;
      shown.win_end = end;
      shown.win_sweep = from;
      shown.win_hold = SWEEP_HOLD - 1;
      show_new(1, from, end);
      return;
   }
   if (shown.win_hold > 0)
      shown.win_hold--;
   else if (shown.win_sweep > floor)
   {
      uint32_t from = shown.win_sweep - floor > WINDOW_LINES ? shown.win_sweep - WINDOW_LINES : floor;
      uint32_t to = shown.win_sweep;
      shown.win_sweep = from;
      shown.win_hold = SWEEP_HOLD - 1;
      show_new(1, from, to);
      return;
   }
   show_dupe();
}

static void present(void)
{
   uint32_t total = gbp_strip_lines(&printer);
   unsigned lines = total > GBP_STRIP_MAX ? GBP_STRIP_MAX : total;

   /* A picture whose lines the ring has since written over cannot be given
    * again: give a new one. */
   if (shown.any && printer.strip_end - shown.from > GBP_RING)
      shown.any = 0;

   if (window_frames)
   {
      present_window();
      reshow = 0;
      return;
   }

   shown.frames_since++;
   if (shown.any && !shown.window && (shown.serial == printer.strip_serial
         || (lines >= shown.to - shown.from && shown.frames_since < PRESENT_EVERY)))
      show_dupe();
   else
      show_new(0, printer.strip_end - lines, printer.strip_end);
   reshow = 0;
}

/* ------------------------------------------------------------------------ */
/* libretro                                                                  */
/* ------------------------------------------------------------------------ */

RETRO_API unsigned retro_api_version(void) { return RETRO_API_VERSION; }

RETRO_API void retro_set_environment(retro_environment_t cb)
{
   bool no_game = true;
   struct retro_log_callback logging;

   static const struct retro_variable vars[] = {
      { OPT_FRAMES, "Paper frames; whole|window" },
      { NULL, NULL }
   };

   environ_cb = cb;
   cb(RETRO_ENVIRONMENT_SET_SUPPORT_NO_GAME, &no_game);
   cb(RETRO_ENVIRONMENT_SET_VARIABLES, (void *)vars);
   if (cb(RETRO_ENVIRONMENT_GET_LOG_INTERFACE, &logging))
      log_cb = logging.log;
}

/* OPT_FRAMES, and the strip it lets out of the slot. The same on every peer of
 * a session, which all run the same frontend. */
static void read_options(void)
{
   struct retro_variable var = { OPT_FRAMES, NULL };
   int window = environ_cb(RETRO_ENVIRONMENT_GET_VARIABLE, &var) && var.value
      && strcmp(var.value, "window") == 0;
   if (window != window_frames)
   {
      window_frames = window;
      shown.any = 0;
   }
   printer.strip_limit = window_frames ? GBP_STRIP_LONG : GBP_STRIP_MAX;
}

RETRO_API void retro_set_video_refresh(retro_video_refresh_t cb) { video_cb = cb; }
RETRO_API void retro_set_audio_sample(retro_audio_sample_t cb) { audio_cb = cb; }
RETRO_API void retro_set_audio_sample_batch(retro_audio_sample_batch_t cb) { audio_batch_cb = cb; }
RETRO_API void retro_set_input_poll(retro_input_poll_t cb) { input_poll_cb = cb; }
RETRO_API void retro_set_input_state(retro_input_state_t cb) { input_state_cb = cb; }

RETRO_API void retro_init(void)
{
   memset(&link_iface, 0, sizeof(link_iface));
   link_iface.interface_version = RETRO_LINK_INTERFACE_VERSION;
   link_iface.ports = link_ports;
   link_have_iface = environ_cb(RETRO_ENVIRONMENT_GET_LINK_INTERFACE, &link_iface)
      && link_iface.interface_version >= 1;
   if (!link_have_iface)
      log_msg(RETRO_LOG_WARN, "the frontend has no link bus; nothing can print\n");
   gbp_init(&printer);
}

RETRO_API void retro_deinit(void)
{
   /* retro_unload_game detached the port: no link call is made here. */
   link_handle = NULL;
}

RETRO_API void retro_get_system_info(struct retro_system_info *info)
{
   memset(info, 0, sizeof(*info));
   info->library_name = CORE_NAME;
   info->library_version = CORE_VERSION;
   info->valid_extensions = "";
   info->need_fullpath = false;
   info->block_extract = false;
}

RETRO_API void retro_get_system_av_info(struct retro_system_av_info *info)
{
   memset(info, 0, sizeof(*info));
   info->timing.fps = 4194304.0 / 70224.0;
   /* The motor and the head (sound.h). Exactly 548.625 samples a frame. */
   info->timing.sample_rate = GBP_SOUND_RATE;
   info->geometry.base_width = GBP_WIDTH;
   info->geometry.base_height = 144;
   info->geometry.max_width = GBP_WIDTH;
   info->geometry.max_height = GBP_STRIP_MAX;
   info->geometry.aspect_ratio = 0.0f;
}

RETRO_API void retro_set_controller_port_device(unsigned port, unsigned device)
{
   (void)port;
   (void)device;
}

RETRO_API void retro_reset(void)
{
   /* Switching a printer off and on clears its RAM and its parser; the paper
    * already out of the slot stays where it is. */
   uint32_t first = printer.strip_first, end = printer.strip_end;
   uint32_t serial = printer.strip_serial;
   uint32_t tears = printer.tear_count;
   uint32_t limit = printer.strip_limit;
   static uint8_t strip[GBP_RING][GBP_WIDTH];

   memcpy(strip, printer.strip, sizeof(strip));
   gbp_init(&printer);
   memcpy(printer.strip, strip, sizeof(strip));
   printer.strip_first = first;
   printer.strip_end = end;
   printer.strip_serial = serial + 1;
   printer.tear_count = tears;
   printer.strip_limit = limit;
   wire.published = 0;
}

RETRO_API void retro_run(void)
{
   int feed, tear;
   int lx, ly;
   bool changed = false;

   if (environ_cb(RETRO_ENVIRONMENT_GET_VARIABLE_UPDATE, &changed) && changed)
      read_options();
   input_poll_cb();
   feed = input_state_cb(0, RETRO_DEVICE_JOYPAD, 0, RETRO_DEVICE_ID_JOYPAD_A) != 0;
   tear = input_state_cb(0, RETRO_DEVICE_JOYPAD, 0, RETRO_DEVICE_ID_JOYPAD_B) != 0;
   lx = input_state_cb(0, RETRO_DEVICE_ANALOG, RETRO_DEVICE_INDEX_ANALOG_LEFT, RETRO_DEVICE_ID_ANALOG_X);
   ly = input_state_cb(0, RETRO_DEVICE_ANALOG, RETRO_DEVICE_INDEX_ANALOG_LEFT, RETRO_DEVICE_ID_ANALOG_Y);

   /* LY, when given, is 1 + the strip's end as the room saw it, modulo
    * TEAR_MOD; otherwise LX is how many lines it saw (0: all of them). */
   if (tear && !prev_tear)
   {
      if (ly > 0)
         gbp_tear_to(&printer, (uint32_t)(ly - 1), TEAR_MOD);
      else
         gbp_tear(&printer, lx > 0 ? (unsigned)lx : gbp_strip_lines(&printer));
   }
   prev_tear = (uint8_t)tear;

   link_frame(feed);
   present();
   {
      unsigned n = gbp_sound_frame(&sound, &printer, wire.now, sound_buf);
      if (n && audio_batch_cb)
         audio_batch_cb(sound_buf, n);
   }
}

RETRO_API bool retro_load_game(const struct retro_game_info *game)
{
   enum retro_pixel_format fmt = RETRO_PIXEL_FORMAT_XRGB8888;
   struct retro_input_descriptor desc[] = {
      { 0, RETRO_DEVICE_JOYPAD, 0, RETRO_DEVICE_ID_JOYPAD_A, "Feed" },
      { 0, RETRO_DEVICE_JOYPAD, 0, RETRO_DEVICE_ID_JOYPAD_B, "Tear" },
      { 0, RETRO_DEVICE_ANALOG, RETRO_DEVICE_INDEX_ANALOG_LEFT, RETRO_DEVICE_ID_ANALOG_X, "Lines to tear" },
      { 0, RETRO_DEVICE_ANALOG, RETRO_DEVICE_INDEX_ANALOG_LEFT, RETRO_DEVICE_ID_ANALOG_Y, "Line to tear to" },
      { 0, 0, 0, 0, NULL }
   };
   (void)game;

   if (!environ_cb(RETRO_ENVIRONMENT_SET_PIXEL_FORMAT, &fmt))
   {
      log_msg(RETRO_LOG_ERROR, "XRGB8888 is not supported\n");
      return false;
   }
   environ_cb(RETRO_ENVIRONMENT_SET_INPUT_DESCRIPTORS, desc);

   gbp_init(&printer);
   gbp_sound_init(&sound);
   memset(&wire, 0, sizeof(wire));
   prev_tear = 0;
   memset(&shown, 0, sizeof(shown));
   reshow = 0;
   read_options();
   link_attach();
   return true;
}

RETRO_API bool retro_load_game_special(unsigned type, const struct retro_game_info *info, size_t num)
{
   (void)type;
   (void)info;
   (void)num;
   return false;
}

RETRO_API void retro_unload_game(void)
{
   link_detach();
}

RETRO_API unsigned retro_get_region(void) { return RETRO_REGION_NTSC; }

RETRO_API size_t retro_serialize_size(void)
{
   return sizeof(core_state);
}

RETRO_API bool retro_serialize(void *data, size_t size)
{
   core_state *s = (core_state *)data;
   if (size < sizeof(core_state))
      return false;
   memset(s, 0, sizeof(*s));
   s->magic = STATE_MAGIC;
   s->version = GBP_STATE_VERSION;
   s->size = (uint32_t)sizeof(core_state);
   s->prev_tear = prev_tear;
   s->wire = wire;
   s->sound = sound;
   s->printer = printer;
   s->shown = shown;
   return true;
}

RETRO_API bool retro_unserialize(const void *data, size_t size)
{
   const core_state *s = (const core_state *)data;
   if (size < sizeof(core_state) || s->magic != STATE_MAGIC
         || s->version != GBP_STATE_VERSION || s->size != sizeof(core_state))
      return false;
   prev_tear = s->prev_tear;
   wire = s->wire;
   sound = s->sound;
   printer = s->printer;
   shown = s->shown;
   reshow = 1;
   return true;
}

RETRO_API void retro_cheat_reset(void) {}
RETRO_API void retro_cheat_set(unsigned index, bool enabled, const char *code)
{
   (void)index;
   (void)enabled;
   (void)code;
}

/* System RAM is the printer's own 8 KiB, where the Game Boy's tiles wait for
 * PRINT. Video RAM is the paper: line n's dots at (n % GBP_RING) * GBP_WIDTH,
 * one grey byte a dot, for the newest GBP_RING lines. Read-only views of the
 * state; a frontend or a test reads what came over the cable and what came
 * out of the slot. */
RETRO_API void *retro_get_memory_data(unsigned id)
{
   switch (id)
   {
   case RETRO_MEMORY_SYSTEM_RAM:
      return printer.buffer;
   case RETRO_MEMORY_VIDEO_RAM:
      return printer.strip;
   default:
      return NULL;
   }
}

RETRO_API size_t retro_get_memory_size(unsigned id)
{
   switch (id)
   {
   case RETRO_MEMORY_SYSTEM_RAM:
      return sizeof(printer.buffer);
   case RETRO_MEMORY_VIDEO_RAM:
      return sizeof(printer.strip);
   default:
      return 0;
   }
}
