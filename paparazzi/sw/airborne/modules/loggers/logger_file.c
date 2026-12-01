/*
 * Streamlined logger for optic-flow/Kalman-filter data collection.
 *
 * Retains:
 *   - aircraft kinematics/attitude/body rates
 *   - external-pose receive timing
 *   - moving-target/setup ground truth
 *   - vision timing/validity and centroid
 *   - raw + KF3-filtered OF and image acceleration
 *   - complete KF3 state/covariance/tuning diagnostics
 *   - minimal VS activation + 2 s KF3 pre-roll diagnostics
 *   - lateral OF/yaw controller diagnostics
 *   - logger execution-time diagnostics
 *
 * Real-flight rows also contain NAV setpoints, attitude and thrust demands,
 * captured settle references, and the latest raw OptiTrack position.
 */

#include "logger_file.h"
#include <stdarg.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#ifndef VS_SIM_NO_EXT_POSE
#include <pthread.h>
#endif

#include <math.h>
#include <stdio.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "std.h"
#include "mcu_periph/sys_time.h"
#include "state.h"
#include "firmwares/rotorcraft/guidance/guidance_h.h"
#include "generated/airframe.h"
#include "generated/modules.h"

#include "modules/visual_servoing/visual_servoing.h"
#include "modules/computer_vision/cv_detect_color_object.h"
#include "modules/visual_servoing/vs_distance_observer.h"
#include "modules/visual_servoing/vs_log_utils.h"
#ifdef VS_SIM_NO_EXT_POSE
#include "mcu_periph/sim_clock_bridge.h"
#endif
#include "modules/mission/moving_setup_logger_optitrack.h"
#ifndef VS_SIM_NO_EXT_POSE
#include "firmwares/rotorcraft/guidance/guidance_v.h"
#include "firmwares/rotorcraft/navigation.h"
#include "firmwares/rotorcraft/stabilization.h"
#include "firmwares/rotorcraft/stabilization/stabilization_indi_simple.h"
#include "modules/ins/ins_ext_pose.h"
#endif

#ifndef LOGGER_FILE_PATH
#define LOGGER_FILE_PATH /data/video/usb
#endif

#ifdef VS_SIM_NO_EXT_POSE
static FILE *logger_file = NULL;
static FILE *command_file = NULL;
#if VS_COMMAND_TRACE
static char command_file_buffer[64*1024];
#endif
static double logger_last_flush_s;
static bool logger_exit_registered;
#endif
#ifndef VS_EXPERIMENT_CASE_ID
#define VS_EXPERIMENT_CASE_ID 0
#endif
#ifndef VS_EXPERIMENT_X0_M
#define VS_EXPERIMENT_X0_M 0
#endif
#ifndef NPS_GAZEBO_SYNC_TIME
#define NPS_GAZEBO_SYNC_TIME 0
#endif
#ifndef VS_SELF_OSC_FREQ_HZ
#define VS_SELF_OSC_FREQ_HZ .53
#endif
#ifndef VS_SELF_OSC_AMPLITUDE
#define VS_SELF_OSC_AMPLITUDE 1.123
#endif
#ifndef VS_SELF_OSC_H2_AMPLITUDE
#define VS_SELF_OSC_H2_AMPLITUDE -.608
#endif


static uint32_t logger_last_write_usec = 0;
static uint32_t logger_max_write_usec = 0;

#ifdef VS_SIM_NO_EXT_POSE
static char logger_file_buffer[64 * 1024];
#endif

#if VS_COMMAND_TRACE
static const char logger_command_header[] = "run_id,case_id,time_s,command_us,command_sequence,mu_y_unbounded,mu_y_bounded,mu_y_of,mu_y_yaw,mu_y_active,mu_y_trim,mu_y_final,roll_sp,valid,total_limited,slew_limited,roll_limited,model_z,model_y,model_v,model_ready,vn,ve,vd,an,ae,ad,yaw_rate\n";
#endif

#ifdef VS_SIM_NO_EXT_POSE
typedef FILE LoggerStream;
#define csv_printf fprintf
#define csv_puts fputs
#define csv_putc fputc
#else
struct LoggerCsv {
  char *bytes;
  size_t capacity;
  size_t length;
  bool failed;
};
typedef struct LoggerCsv LoggerStream;

static void csv_printf(LoggerStream *stream, const char *format, ...)
  __attribute__((format(printf, 2, 3)));
static void csv_printf(LoggerStream *stream, const char *format, ...)
{
  if (stream->failed) { return; }
  const size_t room = stream->capacity - stream->length;
  va_list args;
  va_start(args, format);
  const int count = vsnprintf(stream->bytes + stream->length, room, format, args);
  va_end(args);
  if (count < 0 || (size_t)count >= room) { stream->failed = true; }
  else { stream->length += (size_t)count; }
}

static void csv_puts(const char *text, LoggerStream *stream)
{
  if (stream->failed) { return; }
  const size_t length = strlen(text);
  if (length >= stream->capacity - stream->length) { stream->failed = true; return; }
  memcpy(stream->bytes + stream->length, text, length + 1U);
  stream->length += length;
}

static void csv_putc(char byte, LoggerStream *stream)
{
  const char text[] = {byte, '\0'};
  csv_puts(text, stream);
}
#endif

#ifndef VS_SIM_NO_EXT_POSE
/*
 * The core task publishes complete CSV records to a single-producer queue.
 * The writer owns all disk streams. Start, row and stop records share the
 * queue so a rapid stop/start cannot route a row into the next flight file.
 */
#ifndef LOGGER_QUEUE_CAPACITY
#define LOGGER_QUEUE_CAPACITY (1024U * 1024U)
#endif
#if (LOGGER_QUEUE_CAPACITY & (LOGGER_QUEUE_CAPACITY - 1U)) != 0
#error "LOGGER_QUEUE_CAPACITY must be a power of two"
#endif

#define LOGGER_STATE_ROW_BYTES 4096
#define LOGGER_COMMAND_ROW_BYTES 1024

enum LoggerRecordKind { LOG_START, LOG_STATE_ROW, LOG_COMMAND_ROW, LOG_STOP };

struct LoggerRecord {
  uint32_t kind;
  uint32_t length;
};

struct LoggerStart {
  time_t wall_start;
  char directory[1024];
  char state_header[8192];
  char metadata[4096];
};

struct LoggerProducerStats {
  uint32_t state_dropped;
  uint32_t command_dropped;
  uint32_t format_errors;
  uint32_t queue_peak_bytes;
};

struct LoggerWriter {
  FILE *state;
  FILE *command;
  char stats_name[1400];
  uint32_t state_rows;
  uint32_t command_rows;
  uint32_t io_errors;
  uint32_t io_calls_over_50ms;
  uint64_t max_io_usec;
  uint64_t max_io_start_usec;
  uint64_t last_flush_usec;
};

static unsigned char logger_queue[LOGGER_QUEUE_CAPACITY];
static uint32_t logger_head;
static uint32_t logger_tail;
static uint32_t logger_shutdown_requested;
static uint32_t logger_rejected_starts;
static pthread_t logger_thread;
static bool logger_worker_started;
static bool logger_active;
static struct LoggerProducerStats logger_producer;
static struct LoggerStart logger_start_payload;
static char logger_state_row[LOGGER_STATE_ROW_BYTES];
#if VS_COMMAND_TRACE
static char logger_command_row[LOGGER_COMMAND_ROW_BYTES];
static char logger_command_file_buffer[64 * 1024];
#endif
static char logger_file_buffer[64 * 1024];

static void logger_ring_copy(uint32_t pos, void *memory, size_t length, bool to_queue)
{
  unsigned char *p = memory;
  const size_t index = pos & (LOGGER_QUEUE_CAPACITY - 1U);
  const size_t available = LOGGER_QUEUE_CAPACITY - index;
  const size_t first = length < available ? length : available;
  if (to_queue) {
    memcpy(logger_queue + index, p, first);
    if (first < length) { memcpy(logger_queue, p + first, length - first); }
  } else {
    memcpy(p, logger_queue + index, first);
    if (first < length) { memcpy(p + first, logger_queue, length - first); }
  }
}

static bool logger_enqueue(enum LoggerRecordKind kind, void *payload, uint32_t length)
{
  struct LoggerRecord record = {(uint32_t)kind, length};
  const uint32_t head = __atomic_load_n(&logger_head, __ATOMIC_RELAXED);
  const uint32_t tail = __atomic_load_n(&logger_tail, __ATOMIC_ACQUIRE);
  const uint32_t end = head + sizeof(record) + length;
  /* Always leave room for a session's STOP message, even if storage stalls. */
  const uint32_t reserve = kind == LOG_STOP ? 0U : sizeof(record) + sizeof(logger_producer);
  if (end - tail > LOGGER_QUEUE_CAPACITY - reserve) { return false; }
  logger_ring_copy(head, &record, sizeof(record), true);
  logger_ring_copy(head + sizeof(record), payload, length, true);
  if (end - tail > logger_producer.queue_peak_bytes) {
    logger_producer.queue_peak_bytes = end - tail;
  }
  __atomic_store_n(&logger_head, end, __ATOMIC_RELEASE);
  return true;
}

static void logger_enqueue_row(enum LoggerRecordKind kind, struct LoggerCsv *row)
{
  if (row->failed || row->length == 0 || row->bytes[row->length - 1] != '\n') {
    logger_producer.format_errors++;
  } else if (!logger_enqueue(kind, row->bytes, row->length)) {
    if (kind == LOG_STATE_ROW) { logger_producer.state_dropped++; }
    else { logger_producer.command_dropped++; }
  }
}

static void logger_io_time(struct LoggerWriter *writer, uint64_t start)
{
  const uint64_t elapsed = vs_profile_us() - start;
  if (elapsed > writer->max_io_usec) {
    writer->max_io_usec = elapsed;
    writer->max_io_start_usec = start;
  }
  if (elapsed >= 50000U) { writer->io_calls_over_50ms++; }
}

static void logger_writer_close(struct LoggerWriter *writer, FILE **stream)
{
  if (!*stream) { return; }
  const uint64_t start = vs_profile_us();
  if (fclose(*stream)) { writer->io_errors++; }
  logger_io_time(writer, start);
  *stream = NULL;
}

static void logger_writer_flush(struct LoggerWriter *writer)
{
  FILE **streams[] = {&writer->state, &writer->command};
  for (size_t i = 0; i < sizeof(streams) / sizeof(*streams); i++) {
    if (!*streams[i]) { continue; }
    const uint64_t start = vs_profile_us();
    const int failed = fflush(*streams[i]);
    logger_io_time(writer, start);
    if (failed) {
      writer->io_errors++;
      perror("[logger_file] flush");
      logger_writer_close(writer, streams[i]);
    }
  }
  writer->last_flush_usec = vs_profile_us();
}

static void logger_writer_end(struct LoggerWriter *writer, const struct LoggerProducerStats *producer)
{
  logger_writer_close(writer, &writer->state);
  logger_writer_close(writer, &writer->command);
  if (writer->stats_name[0] != '\0') {
    FILE *stats = fopen(writer->stats_name, "wx");
    if (stats) {
      fprintf(stats, "key,value\nstate_rows,%u\ncommand_rows,%u\nstate_dropped,%u\n"
              "command_dropped,%u\nformat_errors,%u\nqueue_peak_bytes,%u\nqueue_capacity_bytes,%u\n"
              "io_errors,%u\nio_calls_over_50ms,%u\nmax_io_usec,%llu\nmax_io_start_monotonic_usec,%llu\n",
              (unsigned)writer->state_rows, (unsigned)writer->command_rows, (unsigned)producer->state_dropped,
              (unsigned)producer->command_dropped, (unsigned)producer->format_errors,
              (unsigned)producer->queue_peak_bytes, (unsigned)LOGGER_QUEUE_CAPACITY,
              (unsigned)writer->io_errors, (unsigned)writer->io_calls_over_50ms,
              (unsigned long long)writer->max_io_usec, (unsigned long long)writer->max_io_start_usec);
      if (fclose(stats)) { perror("[logger_file] stats close"); }
    } else {
      perror("[logger_file] stats open");
    }
  }
  if (producer->state_dropped || producer->command_dropped || producer->format_errors || writer->io_errors) {
    fprintf(stderr, "[logger_file] state drops %u, command drops %u, format errors %u, I/O errors %u\n",
            (unsigned)producer->state_dropped, (unsigned)producer->command_dropped,
            (unsigned)producer->format_errors, (unsigned)writer->io_errors);
  }
  memset(writer, 0, sizeof(*writer));
}

static void logger_writer_start(struct LoggerWriter *writer, const struct LoggerStart *start)
{
  char date_time[32];
  struct tm local_started;
  if (!localtime_r(&start->wall_start, &local_started) ||
      !strftime(date_time, sizeof(date_time), "%Y-%m-%d_%H-%M-%S", &local_started)) {
    fprintf(stderr, "[logger_file] invalid logging start time\n");
    return;
  }
  if (vs_mkdirs(start->directory)) { perror("[logger_file] mkdir"); return; }

  char filename[1400];
  unsigned suffix;
  for (suffix = 0; suffix <= 999; suffix++) {
    snprintf(filename, sizeof(filename), "%s/%s_pprz_%03u.csv", start->directory, date_time, suffix);
    writer->state = fopen(filename, "wx");
    if (writer->state || errno != EEXIST) { break; }
  }
  if (!writer->state) { perror("[logger_file] state open"); return; }
  printf("[logger_file] Start logging to %s...\n", filename);
  snprintf(writer->stats_name, sizeof(writer->stats_name), "%s/%s_logger_stats_%03u.csv",
           start->directory, date_time, suffix);
  setvbuf(writer->state, logger_file_buffer, _IOFBF, sizeof(logger_file_buffer));
  if (fputs(start->state_header, writer->state) == EOF) { writer->io_errors++; }
#if VS_COMMAND_TRACE
  snprintf(filename, sizeof(filename), "%s/%s_command_%03u.csv", start->directory, date_time, suffix);
  writer->command = fopen(filename, "wx");
  if (writer->command) {
    setvbuf(writer->command, logger_command_file_buffer, _IOFBF, sizeof(logger_command_file_buffer));
    if (fputs(logger_command_header, writer->command) == EOF) { writer->io_errors++; }
  } else {
    writer->io_errors++;
    perror("[logger_file] command open");
  }
#endif
  snprintf(filename, sizeof(filename), "%s/%s_metadata_%03u.csv", start->directory, date_time, suffix);
  FILE *metadata = fopen(filename, "wx");
  if (metadata) {
    if (fputs(start->metadata, metadata) == EOF) { writer->io_errors++; }
    logger_writer_close(writer, &metadata);
  } else {
    writer->io_errors++;
    perror("[logger_file] metadata open");
  }
  logger_writer_flush(writer);
}

static bool logger_consume_record(struct LoggerWriter *writer)
{
  static union {
    struct LoggerStart start;
    struct LoggerProducerStats stats;
    char row[LOGGER_STATE_ROW_BYTES];
  } payload;
  const uint32_t tail = __atomic_load_n(&logger_tail, __ATOMIC_RELAXED);
  const uint32_t head = __atomic_load_n(&logger_head, __ATOMIC_ACQUIRE);
  if (tail == head) { return false; }

  struct LoggerRecord record;
  logger_ring_copy(tail, &record, sizeof(record), false);
  logger_ring_copy(tail + sizeof(record), &payload, record.length, false);
  /* Release the queue memory before any storage call can wait. */
  __atomic_store_n(&logger_tail, tail + sizeof(record) + record.length, __ATOMIC_RELEASE);
  if (record.kind == LOG_START) {
    logger_writer_start(writer, &payload.start);
  } else if (record.kind == LOG_STOP) {
    logger_writer_end(writer, &payload.stats);
  } else {
    FILE **stream = record.kind == LOG_STATE_ROW ? &writer->state : &writer->command;
    if (*stream) {
      const uint64_t start = vs_profile_us();
      const size_t written = fwrite(payload.row, 1, record.length, *stream);
      logger_io_time(writer, start);
      if (written == record.length) {
        if (record.kind == LOG_STATE_ROW) { writer->state_rows++; }
        else { writer->command_rows++; }
      } else {
        writer->io_errors++;
        perror("[logger_file] write");
        logger_writer_close(writer, stream);
      }
    }
  }
  return true;
}

static void *logger_writer_main(void *unused)
{
  (void)unused;
  struct LoggerWriter writer = {0};
  for (;;) {
    unsigned n = 0;
    while (n < 128 && logger_consume_record(&writer)) { n++; }
    if (__atomic_exchange_n(&logger_rejected_starts, 0, __ATOMIC_ACQ_REL)) {
      fprintf(stderr, "[logger_file] could not enqueue a logging start\n");
    }
    if ((writer.state || writer.command) && vs_profile_us() - writer.last_flush_usec >= 1000000U) {
      logger_writer_flush(&writer);
    }
    if (n == 0) {
      if (__atomic_load_n(&logger_shutdown_requested, __ATOMIC_ACQUIRE) &&
          __atomic_load_n(&logger_head, __ATOMIC_ACQUIRE) ==
          __atomic_load_n(&logger_tail, __ATOMIC_RELAXED)) { break; }
      const struct timespec idle = {0, 3000000L};
      nanosleep(&idle, NULL);
    }
  }
  return NULL;
}

static void logger_file_shutdown(void)
{
  logger_file_stop();
  __atomic_store_n(&logger_shutdown_requested, 1U, __ATOMIC_RELEASE);
  if (logger_worker_started) { pthread_join(logger_thread, NULL); }
}

static bool logger_start_worker(void)
{
  if (logger_worker_started) { return true; }
  pthread_attr_t attributes;
  int error = pthread_attr_init(&attributes);
  if (error) { return false; }
  const struct sched_param priority = {0};
  error = pthread_attr_setinheritsched(&attributes, PTHREAD_EXPLICIT_SCHED);
  if (!error) { error = pthread_attr_setschedpolicy(&attributes, SCHED_OTHER); }
  if (!error) { error = pthread_attr_setschedparam(&attributes, &priority); }
  if (!error) { error = pthread_create(&logger_thread, &attributes, logger_writer_main, NULL); }
  pthread_attr_destroy(&attributes);
  if (error) { return false; }
  logger_worker_started = true;
  atexit(logger_file_shutdown);
  return true;
}
#endif

static void logger_file_write_camera_fps_header(LoggerStream *file)
{
  csv_printf(
    file,
    "cod_callback_count,"
    "cod_exec_time_us,"
    "cod_exec_time_max_us,"
    "cod_input_count,"
    "cod_accept_count,"
    "cod_reject_count,"
    "cod_init_count,"
    "cod_input_dt_us,"
    "cod_gate_dt_us,"
    "cod_backward_ts_count,"
  );
}

static void logger_file_write_camera_fps_row(LoggerStream *file)
{
  csv_printf(
    file,
    "%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,",
    (unsigned int)cod_callback_count,
    (unsigned int)cod_exec_time_us,
    (unsigned int)cod_exec_time_max_us,
    (unsigned int)cod_input_count,
    (unsigned int)cod_accept_count,
    (unsigned int)cod_reject_count,
    (unsigned int)cod_init_count,
    (unsigned int)cod_input_dt_us,
    (unsigned int)cod_gate_dt_us,
    (unsigned int)cod_backward_ts_count
  );
}

static void logger_file_write_setup_header(LoggerStream *file)
{
  csv_printf(
    file,
    "setup_valid,"
    "setup_target_id,"
    "setup_target_timestamp,"
    "setup_age_ms,"
    "setup_enu_x,"
    "setup_enu_y,"
    "setup_enu_z,"
    "setup_enu_xd,"
    "setup_enu_yd,"
    "setup_enu_zd,"
  );
}

static void logger_file_write_setup_row(LoggerStream *file)
{
  const uint32_t now_ms = get_sys_time_msec();

  const uint32_t setup_age_ms =
    moving_setup.valid
      ? (now_ms - moving_setup.last_rx_time)
      : 0U;

  csv_printf(
    file,
    "%u,%u,%u,%u,"
    "%f,%f,%f,"
    "%f,%f,%f,",
    moving_setup.valid ? 1U : 0U,
    (unsigned int)moving_setup.target_id,
    (unsigned int)moving_setup.target_timestamp,
    (unsigned int)setup_age_ms,
    moving_setup.enu_x,
    moving_setup.enu_y,
    moving_setup.enu_z,
    moving_setup.enu_xd,
    moving_setup.enu_yd,
    moving_setup.enu_zd
  );
}

static void logger_file_write_kf_visual_header(LoggerStream *file)
{
  csv_printf(
    file,

    /* Vision timing / validity. */
    "vs_vision_stamp_us,"
    "vs_vision_sequence,"
    "vs_processed_sequence,"
    "vs_new_frame,"
    "vs_vision_valid,"
    "vs_valid_streak,"
    "vs_of_ready,"
    "vs_vision_dt,"
    "vs_vision_age,"
    "vs_control_dt,"
    "vs_pose_ok,"

    /* Minimal activation / pre-roll diagnostics. */
    "vs_activation_state,"
    "vs_settle_condition,"
    "vs_settle_ready,"
    "kf_warmup_start_us,"
    "kf_warmup_valid_frames,"
    "kf_warmup_elapsed,"
    "kf_warmup_ready,"

    /* Direct visual measurements. */
    "vs_color_count,"
    "vs_centroid_x,"
    "vs_centroid_y,"

    /*
     * Raw finite-difference diagnostics and KF3 output.
     *
     * vs_of_y   = KF3 estimated image velocity / optic flow [px/s]
     * vs_of_y_d = KF3 estimated image acceleration [px/s^2]
     */
    "vs_raw_of_y,"
    "vs_of_y,"
    "vs_raw_of_y_d,"
    "vs_of_y_d,"

    /*
     * KF3 state / prediction diagnostics.
     *
     * State ordering:
     *   [ centroid_y, OF_y, image_acceleration_y ]
     *
     * The true scalar innovation is centroid measurement minus
     * predicted centroid.
     */
    "kf_centroid,"
    "kf_centroid_pred,"
    "kf_x1_pred,"
    "kf_x2_pred,"
    "kf_innov_centroid,"

    /* Complete KF3 posterior covariance P. */
    "kf_p00,"
    "kf_p01,"
    "kf_p02,"
    "kf_p10,"
    "kf_p11,"
    "kf_p12,"
    "kf_p20,"
    "kf_p21,"
    "kf_p22,"

    /*
     * KF3 tuning diagnostics.
     *
     * q11 = Q(OF,OF)
     * q22 = Q(acceleration,acceleration)
     * r11 = centroid measurement variance [px^2]
     * r22 = unused compatibility field (0)
     */
    "kf_q11,"
    "kf_q22,"
    "kf_r11,"
    "kf_r22,"
    "kf_initialized,"

    /* Lateral-controller context. */
    "vs_yaw_vel,"
    "vs_of_scale,"
    "vs_of_scaled,"
    "vs_of_gain,"
    "vs_yaw_gain,"
    "vs_mu_y_of,"
    "vs_mu_y_yaw,"
    "vs_mu_y_fallback,"
    "vs_mu_y_active,"
    "vs_mu_y_control,"
    "vs_using_of,"
    "vs_using_fallback,"
  );
}

static void logger_file_write_kf_visual_row(LoggerStream *file)
{
  csv_printf(
    file,

    /* Vision timing / validity. */
    "%u,%u,%u,"
    "%u,%u,%u,%u,"
    "%f,%f,%f,"
    "%u,"

    /* Activation / KF3 pre-roll. */
    "%u,%u,%u,"
    "%u,%u,"
    "%f,%u,"

    /* Direct visual measurements. */
    "%f,%f,%f,"

    /* Raw diagnostics + KF3 output. */
    "%f,%f,%f,%f,"

    /* KF3 state/prediction + true centroid innovation. */
    "%f,%f,%f,%f,%f,"

    /* Complete 3x3 posterior covariance. */
    "%f,%f,%f,"
    "%f,%f,%f,"
    "%f,%f,%f,"

    /* Tuning + initialized flag. */
    "%f,%f,%f,%f,"
    "%u,"

    /* Lateral-controller context. */
    "%f,%f,%f,%f,%f,"
    "%f,%f,%f,%f,%f,"
    "%u,%u,",

    (unsigned int)visual_servoing.vision_stamp_us,
    (unsigned int)visual_servoing.vision_sequence,
    (unsigned int)visual_servoing.processed_vision_sequence,

    visual_servoing.vision_new_frame ? 1U : 0U,
    visual_servoing.vision_valid ? 1U : 0U,
    (unsigned int)visual_servoing.vision_valid_streak,
    visual_servoing.of_ready ? 1U : 0U,

    visual_servoing.vision_dt,
    visual_servoing.vision_age,
    visual_servoing.control_dt,

    visual_servoing.pose_ok ? 1U : 0U,

    (unsigned int)visual_servoing.activation_state,
    visual_servoing.settle_condition ? 1U : 0U,
    visual_servoing.settle_ready ? 1U : 0U,

    (unsigned int)visual_servoing.kf_warmup_start_us,
    (unsigned int)visual_servoing.kf_warmup_valid_frames,
    visual_servoing.kf_warmup_elapsed,
    visual_servoing.kf_warmup_ready ? 1U : 0U,

    visual_servoing.color_count,
    visual_servoing.box_centroid_x,
    visual_servoing.box_centroid_y,

    visual_servoing.raw_of_y,
    visual_servoing.of_y,
    visual_servoing.raw_of_y_d,
    visual_servoing.of_y_d,

    visual_servoing.kf_centroid,
    visual_servoing.kf_centroid_pred,
    visual_servoing.kf_x1_pred,
    visual_servoing.kf_x2_pred,
    visual_servoing.kf_innov_centroid,

    visual_servoing.kf_p00,
    visual_servoing.kf_p01,
    visual_servoing.kf_p02,

    visual_servoing.kf_p10,
    visual_servoing.kf_p11,
    visual_servoing.kf_p12,

    visual_servoing.kf_p20,
    visual_servoing.kf_p21,
    visual_servoing.kf_p22,

    visual_servoing.kf_q11,
    visual_servoing.kf_q22,
    visual_servoing.kf_r11,
    visual_servoing.kf_r22,

    visual_servoing.kf_initialized ? 1U : 0U,

    visual_servoing.yaw_vel,
    visual_servoing.of_scale,
    visual_servoing.of_scaled,
    visual_servoing.ol_y_OF_gain,
    visual_servoing.ol_y_YAW_gain,

    visual_servoing.mu_y_of,
    visual_servoing.mu_y_yaw,
    visual_servoing.mu_y_fallback,
    visual_servoing.mu_y_active,
    visual_servoing.mu_y_control,

    visual_servoing.using_of_control ? 1U : 0U,
    visual_servoing.using_lateral_fallback ? 1U : 0U
  );
}

static void logger_observer_header(LoggerStream *f)
{
  csv_puts("run_id,case_id,clock_sync,gazebo_pair_s,system_pair_s,clock_offset_s,clock_drift_s,clock_pairs,horizontal_mode,",f);
  csv_puts("b54_capture_raw_us,b54_receive_us,b54_process_us,b54_accepted_sequence,b54_duplicate_count,b54_backward_count,b54_skipped_count,b54_source_age_s,b54_receive_age_s,b54_yaw_at_capture,b54_shadow_mu_y_of,b54_shadow_mu_y_yaw,b54_command_us,b54_command_sequence,b54_command_valid,b54_mu_y_unbounded,b54_mu_y_trim,b54_mu_y_target,b54_mu_y_final,b54_roll_sp,b54_total_limited,b54_slew_limited,b54_roll_limited,b54_oe_count,b54_oe_raw,b54_oe_derivative,b54_oe_output,b54_oe_innovation,b54_oe_variance,b54_oe_p00,b54_oe_p01,b54_oe_p02,b54_oe_p10,b54_oe_p11,b54_oe_p12,b54_oe_p20,b54_oe_p21,b54_oe_p22,b54_observer_h,b54_observer_rho,b54_observer_range_m,b54_observer_initial_h,b54_observer_residual,b54_observer_correction_raw,b54_observer_correction,b54_observer_valid,b54_observer_started,b54_observer_reason,b54_observer_resets,b54_observer_frames,b54_observer_steps,b54_observer_state_epoch_s,b54_observer_available_s,b54_observer_base_epoch_s,b54_observer_A_query_s,b54_held_F,b54_held_E,b54_held_A,b54_held_K,b54_held_g,b54_held_U,b54_model_t,b54_model_z,b54_model_y,b54_model_v,b54_model_u,b54_model_ready,b54_model_seeded,b54_model_warm_elapsed_s,b54_model_sequence,b54_model_resets,b54_vs_module_entry_s,b54_vs_oscillation_onset_s,b54_vs_have_oscillation_onset,b54_vs_entry_n,b54_vs_entry_e,b54_vs_entry_height,b54_vs_entry_vn,b54_vs_entry_ve,b54_vs_entry_vd,",f);
}
static void logger_observer_row(LoggerStream *f)
{
  const struct VsDistanceObserver *o=&vs_distance_observer;
  csv_printf(f,"%s,%u,%u,",vs_run_id(),(unsigned)VS_EXPERIMENT_CASE_ID,(unsigned)NPS_GAZEBO_SYNC_TIME);
#ifdef VS_SIM_NO_EXT_POSE
  csv_printf(f,"%.9f,%.9f,%.9g,%.9g,%u,",sim_clock_bridge.gazebo_s,sim_clock_bridge.system_s,
      sim_clock_bridge.initial_offset_s,sim_clock_bridge.drift_s,(unsigned)sim_clock_bridge.pairs);
#else
  csv_puts("nan,nan,nan,nan,0,",f);
#endif
  csv_printf(f,"%u,",(unsigned)guidance_h.mode);
  csv_printf(f,"%u,",(unsigned)(visual_servoing.vision_capture_raw_us));
  csv_printf(f,"%u,",(unsigned)(visual_servoing.vision_receive_us));
  csv_printf(f,"%u,",(unsigned)(visual_servoing.vision_process_us));
  csv_printf(f,"%u,",(unsigned)(visual_servoing.vision_accepted_sequence));
  csv_printf(f,"%u,",(unsigned)(visual_servoing.vision_duplicate_count));
  csv_printf(f,"%u,",(unsigned)(visual_servoing.vision_backward_count));
  csv_printf(f,"%u,",(unsigned)(visual_servoing.vision_skipped_count));
  csv_printf(f,"%.12g,",(double)(visual_servoing.vision_source_age));
  csv_printf(f,"%.12g,",(double)(visual_servoing.vision_receive_age));
  csv_printf(f,"%.12g,",(double)(visual_servoing.observer_yaw_at_capture));
  csv_printf(f,"%.12g,",(double)(visual_servoing.shadow_mu_y_of));
  csv_printf(f,"%.12g,",(double)(visual_servoing.shadow_mu_y_yaw));
  csv_printf(f,"%u,",(unsigned)(visual_servoing.command_stamp_us));
  csv_printf(f,"%u,",(unsigned)(visual_servoing.command_sequence));
  csv_printf(f,"%u,",(unsigned)(visual_servoing.applied_command_valid));
  csv_printf(f,"%.12g,",(double)(visual_servoing.mu_y_unbounded));
  csv_printf(f,"%.12g,",(double)(visual_servoing.mu_y_trim));
  csv_printf(f,"%.12g,",(double)(visual_servoing.mu_y_target));
  csv_printf(f,"%.12g,",(double)(visual_servoing.mu_y));
  csv_printf(f,"%.12g,",(double)(visual_servoing.roll_sp_cmd));
  csv_printf(f,"%u,",(unsigned)(visual_servoing.lat_total_limited));
  csv_printf(f,"%u,",(unsigned)(visual_servoing.lat_slew_limited));
  csv_printf(f,"%u,",(unsigned)(visual_servoing.roll_limited));
  csv_printf(f,"%.12g,",(double)(o->oe.count));
  csv_printf(f,"%.12g,",(double)(o->oe.OE));
  csv_printf(f,"%.12g,",(double)(o->oe.dot_OE));
  csv_printf(f,"%.12g,",(double)(o->oe_output));
  csv_printf(f,"%.12g,",(double)(o->oe_innovation));
  csv_printf(f,"%.12g,",(double)(o->oe_variance));
  csv_printf(f,"%.12g,",(double)(o->oe.P[0]));
  csv_printf(f,"%.12g,",(double)(o->oe.P[1]));
  csv_printf(f,"%.12g,",(double)(o->oe.P[2]));
  csv_printf(f,"%.12g,",(double)(o->oe.P[3]));
  csv_printf(f,"%.12g,",(double)(o->oe.P[4]));
  csv_printf(f,"%.12g,",(double)(o->oe.P[5]));
  csv_printf(f,"%.12g,",(double)(o->oe.P[6]));
  csv_printf(f,"%.12g,",(double)(o->oe.P[7]));
  csv_printf(f,"%.12g,",(double)(o->oe.P[8]));
  csv_printf(f,"%.12g,",(double)(o->h));
  csv_printf(f,"%.12g,",(double)(o->rho));
  csv_printf(f,"%.12g,",(double)(o->range_m));
  csv_printf(f,"%.12g,",(double)(o->initial_h));
  csv_printf(f,"%.12g,",(double)(o->residual));
  csv_printf(f,"%.12g,",(double)(o->correction_raw));
  csv_printf(f,"%.12g,",(double)(o->correction));
  csv_printf(f,"%u,",(unsigned)(o->valid));
  csv_printf(f,"%u,",(unsigned)(o->started));
  csv_printf(f,"%u,",(unsigned)(o->reason));
  csv_printf(f,"%u,",(unsigned)(o->resets));
  csv_printf(f,"%u,",(unsigned)(o->frames));
  csv_printf(f,"%u,",(unsigned)(o->integration_steps));
  csv_printf(f,"%.12g,",(double)(o->estimate_epoch_s));
  csv_printf(f,"%.12g,",(double)(o->available_s));
  csv_printf(f,"%.12g,",(double)(o->base_t));
  csv_printf(f,"%.12g,",(double)(o->acceleration_query_s));
  csv_printf(f,"%.12g,",(double)(o->held.F));
  csv_printf(f,"%.12g,",(double)(o->held.E));
  csv_printf(f,"%.12g,",(double)(o->held.A));
  csv_printf(f,"%.12g,",(double)(o->held.K));
  csv_printf(f,"%.12g,",(double)(o->held.g));
  csv_printf(f,"%.12g,",(double)(o->held.U));
  csv_printf(f,"%.12g,",(double)(o->model.t));
  csv_printf(f,"%.12g,",(double)(o->model.z));
  csv_printf(f,"%.12g,",(double)(o->model.y));
  csv_printf(f,"%.12g,",(double)(o->model.v));
  csv_printf(f,"%.12g,",(double)(o->model.u));
  csv_printf(f,"%u,",(unsigned)(o->model.ready));
  csv_printf(f,"%u,",(unsigned)(o->model.seeded));
  csv_printf(f,"%.12g,",(double)(o->model.warm_elapsed_s));
  csv_printf(f,"%u,",(unsigned)(o->model.sequence));
  csv_printf(f,"%u,",(unsigned)(o->model.resets));
  csv_printf(f,"%.12g,",(double)(visual_servoing.module_entry_s));
  csv_printf(f,"%.12g,",(double)(visual_servoing.oscillation_onset_s));
  csv_printf(f,"%u,",(unsigned)(visual_servoing.have_oscillation_onset));
  csv_printf(f,"%.12g,",(double)(visual_servoing.entry_n));
  csv_printf(f,"%.12g,",(double)(visual_servoing.entry_e));
  csv_printf(f,"%.12g,",(double)(visual_servoing.entry_height));
  csv_printf(f,"%.12g,",(double)(visual_servoing.entry_vn));
  csv_printf(f,"%.12g,",(double)(visual_servoing.entry_ve));
  csv_printf(f,"%.12g,",(double)(visual_servoing.entry_vd));
}

void logger_file_command_trace(void)
{
#if VS_COMMAND_TRACE
#ifdef VS_SIM_NO_EXT_POSE
  if (!command_file) { return; }
  LoggerStream *output = command_file;
#else
  if (!logger_active) { return; }
  struct LoggerCsv row = {logger_command_row, sizeof(logger_command_row), 0, false};
  LoggerStream *output = &row;
#endif
  const struct VsDistanceObserver *o=&vs_distance_observer;
  const struct NedCoor_f *v=stateGetSpeedNed_f(), *a=stateGetAccelNed_f();
  csv_printf(output,"%s,%u,%.9f,%u,%u,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%u,%u,%u,%u,%.12g,%.12g,%.12g,%u,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n",
    vs_run_id(),(unsigned)VS_EXPERIMENT_CASE_ID,
    visual_servoing_time_s(visual_servoing.command_stamp_us),
    (unsigned)visual_servoing.command_stamp_us,(unsigned)visual_servoing.command_sequence,
    visual_servoing.mu_y_unbounded,visual_servoing.mu_y_control,visual_servoing.mu_y_of,
    visual_servoing.mu_y_yaw,visual_servoing.mu_y_active,visual_servoing.mu_y_trim,
    visual_servoing.mu_y,visual_servoing.roll_sp_cmd,
    (unsigned)visual_servoing.applied_command_valid,(unsigned)visual_servoing.lat_total_limited,
    (unsigned)visual_servoing.lat_slew_limited,(unsigned)visual_servoing.roll_limited,
    o->model.z,o->model.y,o->model.v,(unsigned)o->model.ready,
    v->x,v->y,v->z,a->x,a->y,a->z,stateGetBodyRates_f()->r);
#ifndef VS_SIM_NO_EXT_POSE
  logger_enqueue_row(LOG_COMMAND_ROW, &row);
#endif
#endif

}

static void logger_metadata(LoggerStream *f)
{
  csv_printf(f,"key,value\nrun_id,%s\ncase_id,%u\nclock_sync,%u\nx0_m,%.9g\nf_hz,%.9g\nA1_m_s2,%.9g\nA2_m_s2,%.9g\n",
    vs_run_id(),(unsigned)VS_EXPERIMENT_CASE_ID,(unsigned)NPS_GAZEBO_SYNC_TIME,
    (double)VS_EXPERIMENT_X0_M,(double)VS_SELF_OSC_FREQ_HZ,(double)VS_SELF_OSC_AMPLITUDE,(double)VS_SELF_OSC_H2_AMPLITUDE);
  csv_printf(f,"L,%.17g\ngamma,%.17g\nc_rel,%.17g\nOF_observer_gain,%.17g\nOE_q,%.17g\nOE_output_gain,%.17g\nR0_m,%.17g\nextra_alignment_s,%.17g\nmodel_delay_s,%.17g\nmodel_gain,%.17g\nmodel_T_s,%.17g\nmodel_slew,%.17g\nmodel_drag,%.17g\nmax_step_s,%.17g\nvision_timeout_s,%.17g\n",
    (double)VS_OBS_L,(double)VS_OBS_GAMMA,(double)VS_OBS_C_REL,(double)VS_OBS_OF_GAIN,
    (double)VS_OE_Q,(double)VS_OE_GAIN,(double)VS_OBS_INITIAL_R_M,(double)VS_OBS_ACCEL_ALIGNMENT_S,
    (double)VS_MODEL_DELAY_S,(double)VS_MODEL_GAIN,(double)VS_MODEL_T_S,(double)VS_MODEL_SLEW,
    (double)VS_MODEL_DRAG,(double)VS_OBS_MAX_STEP_S,(double)VS_OBS_TIMEOUT_S);
  csv_printf(f,"normalizer_ETA,%.17g\nnormalizer_AO,%.17g\nnormalizer_AA,%.17g\nnormalizer_delay_s,%.17g\nh0_window_s,%.17g\nmodel_quiet_warmup_s,%.17g\n",
    (double)VS_OBS_ETA,(double)VS_OBS_AO,(double)VS_OBS_AA,(double)VS_OBS_NORMALIZATION_DELAY_S,
    (double)VS_OBS_H0_WINDOW_S,(double)VS_MODEL_QUIET_WARMUP_S);
  csv_printf(f,"OF_control_gain,%.12g\nyaw_control_gain,%.12g\nOF_pixel_scale,%.12g\nlat_accel_max,%.12g\nlat_accel_slew,%.12g\nroll_max_deg,%.12g\n",
    (double)visual_servoing.ol_y_OF_gain,(double)visual_servoing.ol_y_YAW_gain,(double)visual_servoing.of_scale,
    (double)visual_servoing.lat_max_accel,(double)visual_servoing.lat_accel_slew,(double)visual_servoing.max_roll_deg);
  csv_puts("build_profile," VS_OBSERVER_PROFILE "\n",f);
#ifdef VS_SIM_NO_EXT_POSE
  csv_puts("estimator_time_base,physical_seconds_in_NPS\n",f);
#else
  csv_puts("estimator_time_base,autopilot_system_seconds\n",f);
#endif
  csv_printf(f,"OF_buffer_s,%.17g\nOE_buffer_s,%.17g\n",
    (double)VS_OBS_OF_BUFFER_S,(double)VS_OBS_OE_BUFFER_S);
  csv_puts("OE_initial_sd,0.5\nOE_derivative_initial_sd,2\ncount_absolute_sd,1\ncount_relative_sd,0.015\n",f);
#ifdef MT9F002_TARGET_FPS
  csv_printf(f,"camera_configured_hz,%g\n",(double)MT9F002_TARGET_FPS);
#endif
  csv_puts("scan_stride_x,2\nscan_stride_y,2\nstate_epoch_assumption,availability_minus_configured_visual_delay_phase_approximation\n",f);
#ifdef SYS_TIME_FREQUENCY
  csv_printf(f,"sys_time_frequency,%u\n",(unsigned)SYS_TIME_FREQUENCY);
#endif
#ifdef PERIODIC_FREQUENCY
  csv_printf(f,"periodic_frequency,%u\n",(unsigned)PERIODIC_FREQUENCY);
#endif
#ifdef VS_KF3_SIGMA_JERK_PX_S3
  csv_printf(f,"centroid_sigma_jerk,%.12g\ncentroid_initial_OF_sd,%.12g\ncentroid_initial_OFD_sd,%.12g\n",
    (double)VS_KF3_SIGMA_JERK_PX_S3,(double)VS_KF3_INITIAL_OF_STD_PX_S,(double)VS_KF3_INITIAL_OFD_STD_PX_S2);
#endif
}

#ifndef VS_SIM_NO_EXT_POSE
static void logger_file_write_hover_header(LoggerStream *file)
{
  csv_puts(
    ",nav_alt_requested_m,nav_alt_active_m,nav_alt_sp_m,nav_alt_ref_m"
    ",nav_sp_n_m,nav_sp_e_m,nav_ref_n_m,nav_ref_e_m,nav_ref_vn_mps,nav_ref_ve_mps"
    ",nav_h_p_gain,nav_h_d_gain,nav_h_i_gain,nav_h_d_n_rad,nav_h_d_e_rad"
    ",nav_v_mode,nav_v_p_gain,nav_v_d_gain,nav_v_i_gain,nav_hover_throttle"
    ",att_sp_phi_rad,att_sp_theta_rad,att_sp_psi_rad,cmd_thrust"
    ",vs_settle_ref_n_m,vs_settle_ref_e_m,vs_settle_ref_height_m"
    ",vs_settle_elapsed_s,vs_settle_roll_trim_valid"
    ",optitrack_pos_e_m,optitrack_pos_n_m,optitrack_pos_up_m,optitrack_ready,optitrack_fresh"
    ",indi_g1_p,indi_g1_q,indi_g1_r,indi_g2,nav_h_i_n_rad,nav_h_i_e_rad,vs_pitch_trim_rad",
    file
  );
}

static void logger_file_write_hover_row(LoggerStream *file)
{
  /* Requested and latched NAV altitude are ENU. Guidance z is NED. */
  csv_printf(file, ",%.6f,%.6f,%.6f,%.6f",
    POS_FLOAT_OF_BFP(nav_altitude),
    POS_FLOAT_OF_BFP(nav_flight_altitude),
    -POS_FLOAT_OF_BFP(guidance_v_z_sp),
    -POS_FLOAT_OF_BFP(guidance_v_z_ref));
  csv_printf(file, ",%.6f,%.6f,%.6f,%.6f,%.6f,%.6f",
    POS_FLOAT_OF_BFP(guidance_h.sp.pos.x),
    POS_FLOAT_OF_BFP(guidance_h.sp.pos.y),
    POS_FLOAT_OF_BFP(guidance_h.ref.pos.x),
    POS_FLOAT_OF_BFP(guidance_h.ref.pos.y),
    SPEED_FLOAT_OF_BFP(guidance_h.ref.speed.x),
    SPEED_FLOAT_OF_BFP(guidance_h.ref.speed.y));
  csv_printf(file, ",%d,%d,%d,%.6f,%.6f",
    (int)guidance_h.gains.p, (int)guidance_h.gains.d, (int)guidance_h.gains.i,
    ANGLE_FLOAT_OF_BFP(guidance_h_d_cmd_diag.x),
    ANGLE_FLOAT_OF_BFP(guidance_h_d_cmd_diag.y));
  csv_printf(file, ",%u,%d,%d,%d,%.6f",
    (unsigned)guidance_v_mode, (int)guidance_v_kp, (int)guidance_v_kd,
    (int)guidance_v_ki, guidance_v_nominal_throttle);
  csv_printf(file, ",%.6f,%.6f,%.6f,%d",
    ANGLE_FLOAT_OF_BFP(stab_att_sp_euler.phi),
    ANGLE_FLOAT_OF_BFP(stab_att_sp_euler.theta),
    ANGLE_FLOAT_OF_BFP(stab_att_sp_euler.psi),
    (int)stabilization_cmd[COMMAND_THRUST]);
  csv_printf(file, ",%.6f,%.6f,%.6f,%.6f,%u",
    visual_servoing.settle_ref_n, visual_servoing.settle_ref_e,
    visual_servoing.settle_ref_height, visual_servoing.settle_elapsed,
    (unsigned)visual_servoing.roll_trim_average_valid);
  csv_printf(file, ",%.6f,%.6f,%.6f,%u,%u",
    ins_ext_pose_raw_enu_x, ins_ext_pose_raw_enu_y, ins_ext_pose_raw_enu_z,
    (unsigned)ins_ext_pose_is_ready(), (unsigned)ins_ext_pose_is_fresh());
  csv_printf(file, ",%.6f,%.6f,%.6f,%.6f",
    indi.g1.p, indi.g1.q, indi.g1.r, indi.g2);
  csv_printf(file, ",%.6f,%.6f,%.6f",
    ANGLE_FLOAT_OF_BFP(guidance_h_i_cmd_diag.x),
    ANGLE_FLOAT_OF_BFP(guidance_h_i_cmd_diag.y),
    visual_servoing.activation_state == VS_ACTIVATION_ACTIVE ? visual_servoing.pitch_trim : NAN);
}
#endif

static void logger_file_write_header(LoggerStream *file)
{
  csv_printf(file, "time,");

  /* State estimate used to relate visual motion to vehicle motion. */
  csv_printf(file, "pos_x,pos_y,pos_z,");
  csv_printf(file, "vel_x,vel_y,vel_z,");
  csv_printf(file, "acc_x,acc_y,acc_z,");
  csv_printf(file, "att_phi,att_theta,att_psi,");
  csv_printf(file, "body_p,body_q,body_r,");

#ifdef INS_EXT_POSE_H
  /*
   * Keep only receive timing/age rather than the full external-pose
   * diagnostic dump. This is enough to reject stale-pose intervals.
   */
  csv_printf(
    file,
    "ext_rx_count,"
    "ext_last_rx_usec,"
    "ext_dt_usec,"
    "ext_age_usec,"
    "ext_new_sample,"
  );
#endif

  logger_file_write_camera_fps_header(file);
  logger_file_write_setup_header(file);
  logger_file_write_kf_visual_header(file);
  logger_observer_header(file);

  csv_printf(
    file,
    "logger_write_usec,"
    "logger_max_write_usec"
  );
#ifndef VS_SIM_NO_EXT_POSE
  logger_file_write_hover_header(file);
#endif
  csv_putc('\n', file);
}

static void logger_file_write_row(LoggerStream *file)
{
  struct NedCoor_f *pos = stateGetPositionNed_f();
  struct NedCoor_f *vel = stateGetSpeedNed_f();
  struct NedCoor_f *acc = stateGetAccelNed_f();
  struct FloatEulers *att = stateGetNedToBodyEulers_f();
  struct FloatRates *body_rates = stateGetBodyRates_f();

  csv_printf(file, "%f,", get_sys_time_float());

  csv_printf(file, "%f,%f,%f,", pos->x, pos->y, pos->z);
  csv_printf(file, "%f,%f,%f,", vel->x, vel->y, vel->z);
  csv_printf(file, "%f,%f,%f,", acc->x, acc->y, acc->z);
  csv_printf(file, "%f,%f,%f,", att->phi, att->theta, att->psi);
  csv_printf(file, "%f,%f,%f,", body_rates->p, body_rates->q, body_rates->r);

#ifdef INS_EXT_POSE_H
  const uint32_t logger_now_usec = get_sys_time_usec();

  const uint32_t ext_age_usec =
    (ins_ext_pose_rx_count > 0U)
      ? (logger_now_usec - ins_ext_pose_last_rx_usec)
      : 0U;

  static uint32_t previous_ext_rx_count = 0U;

  const uint8_t ext_new_sample =
    (ins_ext_pose_rx_count != previous_ext_rx_count)
      ? 1U
      : 0U;

  previous_ext_rx_count = ins_ext_pose_rx_count;

  csv_printf(
    file,
    "%u,%u,%u,%u,%u,",
    (unsigned int)ins_ext_pose_rx_count,
    (unsigned int)ins_ext_pose_last_rx_usec,
    (unsigned int)ins_ext_pose_dt_usec,
    (unsigned int)ext_age_usec,
    (unsigned int)ext_new_sample
  );
#endif

  logger_file_write_camera_fps_row(file);
  logger_file_write_setup_row(file);
  logger_file_write_kf_visual_row(file);
  logger_observer_row(file);

  /*
   * These describe the previous completed logger call; the current
   * call duration is only known after this row is emitted.
   */
  csv_printf(
    file,
    "%u,%u",
    (unsigned int)logger_last_write_usec,
    (unsigned int)logger_max_write_usec
  );
#ifndef VS_SIM_NO_EXT_POSE
  logger_file_write_hover_row(file);
#endif
  csv_putc('\n', file);
}

#ifdef VS_SIM_NO_EXT_POSE
void logger_file_start(void)
{
  if (logger_file) { return; }
  const char *directory=getenv("B54_LOG_DIR");
  if (!directory || !*directory) { directory=STRINGIFY(LOGGER_FILE_PATH); }
  if (vs_mkdirs(directory)) { perror("[logger_file] mkdir"); return; }
  char filename[1400], command_name[1400], metadata_name[1400];
  /* Human-readable local wall time for filenames; keep CSV run_id unchanged. */
  const time_t started=time(NULL);
  struct tm local_started;
  char date_time[32];
  if (started==(time_t)-1 || !localtime_r(&started,&local_started) ||
      !strftime(date_time,sizeof(date_time),"%Y-%m-%d_%H-%M-%S",&local_started)) {
    fprintf(stderr,"[logger_file] Could not format the local logging date/time.\n");
    return;
  }
  unsigned suffix=0;
  for (;;) {
    snprintf(filename,sizeof(filename),"%s/%s_pprz_%03u.csv",directory,date_time,suffix);
    logger_file=fopen(filename,"wx");
    if (logger_file || errno!=EEXIST || ++suffix>999) { break; }
  }
  if (!logger_file) { perror("[logger_file] open"); return; }
  snprintf(command_name,sizeof(command_name),"%s/%s_command_%03u.csv",directory,date_time,suffix);
  snprintf(metadata_name,sizeof(metadata_name),"%s/%s_metadata_%03u.csv",directory,date_time,suffix);
#if VS_COMMAND_TRACE
  command_file=fopen(command_name,"wx");
  if (!command_file) { perror("[logger_file] command trace open"); logger_file_stop(); return; }
  setvbuf(command_file,command_file_buffer,_IOFBF,sizeof(command_file_buffer));
  fputs(logger_command_header, command_file);
#endif
  FILE *metadata=fopen(metadata_name,"wx");
  if (!metadata) { perror("[logger_file] metadata open"); logger_file_stop(); return; }
  logger_metadata(metadata); fclose(metadata);
  logger_file_logger_file_periodic_status=MODULES_RUN;
  logger_last_flush_s=visual_servoing_time_s(get_sys_time_usec());
  if (!logger_exit_registered) { atexit(logger_file_stop); logger_exit_registered=true; }

  if (setvbuf(
        logger_file,
        logger_file_buffer,
        _IOFBF,
        sizeof(logger_file_buffer)
      ) != 0) {

    printf(
      "[logger_file] WARNING: could not configure file buffer.\n"
    );
  }

  logger_last_write_usec = 0U;
  logger_max_write_usec = 0U;

  printf(
    "[logger_file] Start logging to %s...\n",
    filename
  );

  logger_file_write_header(logger_file);

  /* One startup flush only; periodic logging remains buffered. */
  fflush(logger_file);
}

void logger_file_stop(void)
{
  if (command_file) { fclose(command_file); command_file=NULL; }
  if (logger_file != NULL) {
    fclose(logger_file);
    logger_file = NULL;
  }
}

void logger_file_periodic(void)
{
  if (logger_file == NULL) {
    return;
  }

  const uint64_t write_start_usec = vs_profile_us();

  logger_file_write_row(logger_file);
  const double now=visual_servoing_time_s(get_sys_time_usec());
  if (now-logger_last_flush_s>=1.) {
    logger_last_flush_s=now;
    if (fflush(logger_file) || (command_file && fflush(command_file))) {
      perror("[logger_file] flush"); logger_file_stop(); return;
    }
  }
  if (ferror(logger_file) || (command_file && ferror(command_file))) {
    perror("[logger_file] write"); logger_file_stop(); return;
  }

  logger_last_write_usec =
    vs_profile_us() - write_start_usec;

  if (logger_last_write_usec >
      logger_max_write_usec) {

    logger_max_write_usec =
      logger_last_write_usec;
  }
}
#else
void logger_file_start(void)
{
  if (logger_active) { return; }
  if (!logger_start_worker()) {
    fprintf(stderr, "[logger_file] could not start the storage writer\n");
    return;
  }
  const char *directory = getenv("B54_LOG_DIR");
  if (!directory || !*directory) { directory = STRINGIFY(LOGGER_FILE_PATH); }
  if (strlen(directory) >= sizeof(logger_start_payload.directory)) {
    __atomic_add_fetch(&logger_rejected_starts, 1U, __ATOMIC_RELAXED);
    return;
  }
  strcpy(logger_start_payload.directory, directory);
  logger_start_payload.wall_start = time(NULL);
  struct LoggerCsv header = {logger_start_payload.state_header, sizeof(logger_start_payload.state_header), 0, false};
  struct LoggerCsv metadata = {logger_start_payload.metadata, sizeof(logger_start_payload.metadata), 0, false};
  logger_file_write_header(&header);
  logger_metadata(&metadata);
  memset(&logger_producer, 0, sizeof(logger_producer));
  if (header.failed || metadata.failed || logger_start_payload.wall_start == (time_t)-1 ||
      !logger_enqueue(LOG_START, &logger_start_payload, sizeof(logger_start_payload))) {
    __atomic_add_fetch(&logger_rejected_starts, 1U, __ATOMIC_RELAXED);
    return;
  }
  logger_last_write_usec = logger_max_write_usec = 0;
  logger_active = true;
  logger_file_logger_file_periodic_status = MODULES_RUN;
}

void logger_file_stop(void)
{
  if (!logger_active) { return; }
  logger_active = false;
  (void)logger_enqueue(LOG_STOP, &logger_producer, sizeof(logger_producer));
}

void logger_file_periodic(void)
{
  if (!logger_active) { return; }
  const uint64_t start = vs_profile_us();
  struct LoggerCsv row = {logger_state_row, sizeof(logger_state_row), 0, false};
  logger_file_write_row(&row);
  logger_enqueue_row(LOG_STATE_ROW, &row);
  logger_last_write_usec = vs_profile_us() - start;
  if (logger_last_write_usec > logger_max_write_usec) { logger_max_write_usec = logger_last_write_usec; }
}
#endif
