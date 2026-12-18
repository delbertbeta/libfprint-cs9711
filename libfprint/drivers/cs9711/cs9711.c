/*
 * Chipsailing CS9711Fingprint driver (revo-linux enhanced fork)
 *
 * Modified based on driver vfs301* so keeping original notice:
 *
 * Copyright (c) 2011-2012 Andrej Krutak <dev@andree.sk>
 *
 * Incorporates protocol findings, press-loop frame settling, async USB OUT,
 * deactivation safety, and thermal model fixes for CS9711 (2541:0236/9711).
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with this library; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA
 */

#define FP_COMPONENT "cs9711"

#include <math.h>
#include <time.h>

#include "drivers_api.h"
#include "cs9711.h"

G_DEFINE_TYPE (FpDeviceCs9711, fpi_device_cs9711, FP_TYPE_IMAGE_DEVICE)

#define CS9711_SENSOR_WIDTH  34
#define CS9711_SENSOR_HEIGHT 236

#define CS9711_DEFAULT_WAIT_TIMEOUT 300
#define CS9711_DEFAULT_RESET_SLEEP  100
#define CS9711_DRAIN_TIMEOUT        50
#define CS9711_MAX_DRAIN_READS      4
#define CS9711_LIFT_POLL_TIMEOUT    180
#define CS9711_MAX_INIT_RETRIES     2
#define CS9711_MAX_BAD_READS        3

#ifndef CS9711_SETTLE_MAD
#define CS9711_SETTLE_MAD 8.0
#endif
#ifndef CS9711_SETTLE_MAX_FRAMES
#define CS9711_SETTLE_MAX_FRAMES 3
#endif

#define CS9711_SEND_ENDPOINT    0x01
#define CS9711_RECEIVE_ENDPOINT 0x81

#define CS9711_FP_CMD_LEN_1    8
#define CS9711_FP_RECV_LEN_1   8000
#define CS9711_FP_RECV_LEN_2   24
#define CS9711_FP_RECV_LEN_MAX CS9711_FP_RECV_LEN_1

#define CS9711_FP_CMD_TYPE_INIT  1
#define CS9711_FP_CMD_TYPE_SLEEP 2 /* Sleep/Wake (called RESET in older drivers) */
#define CS9711_FP_CMD_TYPE_SCAN  4

#define CS9711_FP_CMD_STATE_RESULT_EXPECTED { 0xea, 0x01, 0x62, 0xa0, 0x00, 0x00, 0xc3, 0xea }

/* Blank/quality gates on 68x118 8-bit grayscale frame */
#define CS9711_BLANK_PIXEL_THRESH   235
#define CS9711_SETTLE_MAX_BLANK     0.20
#define CS9711_VERIFY_MAX_BLANK     0.55
#define CS9711_ENROLL_MAX_BLANK     0.42
#define CS9711_VERIFY_MIN_STD       12.0
#define CS9711_ENROLL_MIN_STD       13.0

/************************** HELPERS *************************************/

static gint64
now_ms (void)
{
  struct timespec ts;

  clock_gettime (CLOCK_MONOTONIC, &ts);
  return (gint64) ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static void
frame_quality_metrics (const guint8 *frame,
                       double       *out_blank_ratio,
                       double       *out_stddev)
{
  guint blank = 0;
  double sum = 0.0;
  double sum_sq = 0.0;

  for (gsize i = 0; i < CS9711_FRAME_SIZE; i++)
    {
      guint8 v = frame[i];
      if (v > CS9711_BLANK_PIXEL_THRESH)
        blank++;
      sum += (double) v;
      sum_sq += (double) v * (double) v;
    }

  double mean = sum / CS9711_FRAME_SIZE;
  double var = (sum_sq / CS9711_FRAME_SIZE) - mean * mean;

  *out_blank_ratio = (double) blank / CS9711_FRAME_SIZE;
  *out_stddev = var > 0.0 ? sqrt (var) : 0.0;
}

static double
frame_mad (const guint8 *a, const guint8 *b)
{
  guint64 sum = 0;

  for (gsize i = 0; i < CS9711_FRAME_SIZE; i++)
    sum += ABS ((int) a[i] - (int) b[i]);

  return (double) sum / CS9711_FRAME_SIZE;
}

static gboolean
frame_passes_quality (FpDevice *dev, double blank_ratio, double stddev)
{
  gboolean is_enroll = (fpi_device_get_current_action (dev) == FPI_DEVICE_ACTION_ENROLL);
  double max_blank = is_enroll ? CS9711_ENROLL_MAX_BLANK : CS9711_VERIFY_MAX_BLANK;
  double min_std = is_enroll ? CS9711_ENROLL_MIN_STD : CS9711_VERIFY_MIN_STD;

  return (blank_ratio <= max_blank) && (stddev >= min_std);
}

/** Asynchronous USB bulk OUT helper (never spins a nested main loop) */
static void
usb_send_out (FpDevice              *dev,
              FpiSsm                *ssm,
              guint8                 type,
              FpiUsbTransferCallback callback,
              gpointer               user_data)
{
  guint8 *data = g_malloc0 (CS9711_FP_CMD_LEN_1);
  FpiUsbTransfer *transfer;

  data[0] = data[CS9711_FP_CMD_LEN_1 - 1] = 0xEA;
  data[1] = data[CS9711_FP_CMD_LEN_1 - 2] = type;

  transfer = fpi_usb_transfer_new (dev);
  transfer->short_is_error = FALSE;
  transfer->ssm = ssm;
  fpi_usb_transfer_fill_bulk_full (transfer, CS9711_SEND_ENDPOINT,
                                   data, CS9711_FP_CMD_LEN_1, g_free);
  fpi_usb_transfer_submit (transfer, CS9711_DEFAULT_WAIT_TIMEOUT,
                           NULL, callback, user_data);
}

/** Asynchronous USB bulk IN helper */
static void
usb_read_in (FpDevice              *dev,
             FpiSsm                *ssm,
             gsize                  length,
             guint                  timeout_in_ms,
             GCancellable          *cancellable,
             FpiUsbTransferCallback callback,
             gpointer               user_data)
{
  FpiUsbTransfer *transfer;
  gsize actual_length = MIN (length, (gsize) CS9711_FP_RECV_LEN_MAX);

  transfer = fpi_usb_transfer_new (dev);
  transfer->short_is_error = FALSE;
  transfer->ssm = ssm;
  fpi_usb_transfer_fill_bulk (transfer, CS9711_RECEIVE_ENDPOINT, actual_length);
  fpi_usb_transfer_submit (transfer, timeout_in_ms, cancellable, callback, user_data);
}

/************************** INIT SSM *************************************/

enum {
  M_INIT_FLUSH_DRAIN = 0,
  M_INIT_FLUSH_SLEEP,
  M_INIT_FLUSH_DRAIN_AGAIN,
  M_INIT_SEND_QUERY,
  M_INIT_RECV_STATUS,
  M_INIT_STATE_COUNT,
};

static void
m_init_drain_cb (FpiUsbTransfer *transfer,
                 FpDevice       *dev,
                 gpointer        user_data,
                 GError         *error)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);
  FpiSsm *ssm = transfer->ssm;

  if (error)
    {
      if (!g_error_matches (error, G_USB_DEVICE_ERROR, G_USB_DEVICE_ERROR_TIMED_OUT))
        fp_dbg ("Init drain ended with: %s", error->message);
      g_clear_error (&error);
      /* On initial drain, if sensor was already clean (0 stale bytes), skip
       * sending an idle SLEEP (0x02) which can trigger USB re-enumeration. */
      if (fpi_ssm_get_cur_state (ssm) == M_INIT_FLUSH_DRAIN &&
          self->drain_reads == 0 &&
          self->init_retries == 0)
        fpi_ssm_jump_to_state (ssm, M_INIT_SEND_QUERY);
      else
        fpi_ssm_next_state (ssm);
      return;
    }

  fp_dbg ("Drained %lu stale bytes during init", (unsigned long) transfer->actual_length);
  if (++self->drain_reads < CS9711_MAX_DRAIN_READS)
    fpi_ssm_jump_to_state (ssm, fpi_ssm_get_cur_state (ssm));
  else
    fpi_ssm_next_state (ssm);
}

static void
m_init_sleep_cb (FpiUsbTransfer *transfer,
                 FpDevice       *dev,
                 gpointer        user_data,
                 GError         *error)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);

  if (error)
    {
      fp_dbg ("Init flush SLEEP failed (%s), continuing", error->message);
      g_clear_error (&error);
    }
  self->drain_reads = 0;
  fpi_ssm_next_state (transfer->ssm);
}

static void
m_init_query_send_cb (FpiUsbTransfer *transfer,
                      FpDevice       *dev,
                      gpointer        user_data,
                      GError         *error)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);
  FpiSsm *ssm = transfer->ssm;

  if (error)
    {
      if (self->init_retries < CS9711_MAX_INIT_RETRIES)
        {
          fp_warn ("INIT send failed (%s), retrying flush (%u/%u)",
                   error->message, self->init_retries + 1, CS9711_MAX_INIT_RETRIES);
          g_clear_error (&error);
          self->init_retries++;
          self->drain_reads = 0;
          fpi_ssm_jump_to_state (ssm, M_INIT_FLUSH_DRAIN);
        }
      else
        {
          fpi_ssm_mark_failed (ssm, error);
        }
      return;
    }

  fpi_ssm_next_state (ssm);
}

static void
m_init_recv_cb (FpiUsbTransfer *transfer,
                FpDevice       *dev,
                gpointer        user_data,
                GError         *error)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);
  FpiSsm *ssm = transfer->ssm;
  const guint8 expected[] = CS9711_FP_CMD_STATE_RESULT_EXPECTED;

  if (error || transfer->actual_length != CS9711_FP_CMD_LEN_1)
    {
      if (!error)
        error = g_error_new (FP_DEVICE_ERROR, FP_DEVICE_ERROR_PROTO,
                             "Init: expected %d bytes but got %lu",
                             CS9711_FP_CMD_LEN_1,
                             (unsigned long) transfer->actual_length);

      if (self->init_retries < CS9711_MAX_INIT_RETRIES)
        {
          fp_warn ("INIT response invalid (%s), retrying flush (%u/%u)",
                   error->message, self->init_retries + 1, CS9711_MAX_INIT_RETRIES);
          g_clear_error (&error);
          self->init_retries++;
          self->drain_reads = 0;
          fpi_ssm_jump_to_state (ssm, M_INIT_FLUSH_DRAIN);
        }
      else
        {
          fp_err ("INIT failed permanently: %s", error->message);
          fpi_ssm_mark_failed (ssm, error);
        }
      return;
    }

  if (memcmp (transfer->buffer, expected, CS9711_FP_CMD_LEN_1) == 0)
    fp_dbg ("Init response valid (Chip ID 0x62A0)");
  else
    fp_warn ("Init response differs from 0x62A0 default, continuing");

  fpi_ssm_mark_completed (ssm);
}

static void
m_init_state (FpiSsm *ssm, FpDevice *dev)
{
  switch (fpi_ssm_get_cur_state (ssm))
    {
    case M_INIT_FLUSH_DRAIN:
    case M_INIT_FLUSH_DRAIN_AGAIN:
      usb_read_in (dev, ssm, CS9711_FP_RECV_LEN_MAX, CS9711_DRAIN_TIMEOUT,
                   NULL, m_init_drain_cb, NULL);
      break;

    case M_INIT_FLUSH_SLEEP:
      usb_send_out (dev, ssm, CS9711_FP_CMD_TYPE_SLEEP, m_init_sleep_cb, NULL);
      break;

    case M_INIT_SEND_QUERY:
      usb_send_out (dev, ssm, CS9711_FP_CMD_TYPE_INIT, m_init_query_send_cb, NULL);
      break;

    case M_INIT_RECV_STATUS:
      /* Never pass cancellable on INIT read: interrupting an 8-byte INIT reply
       * leaves the sensor out of sync and causes USB re-enumeration. */
      usb_read_in (dev, ssm, CS9711_FP_RECV_LEN_MAX, CS9711_DEFAULT_WAIT_TIMEOUT,
                   NULL, m_init_recv_cb, NULL);
      break;

    default:
      g_assert_not_reached ();
    }
}

static void
m_init_complete (FpiSsm *ssm, FpDevice *dev, GError *error)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);

  self->init_ssm = NULL;

  if (!error && fpi_device_action_is_cancelled (dev))
    g_cancellable_set_error_if_cancelled (fpi_device_get_cancellable (dev), &error);

  fpi_image_device_activate_complete (FP_IMAGE_DEVICE (dev), error);
}

/************************** PRESS LOOP SSM *********************************/

enum {
  M_LOOP_INIT_SEND = 0,
  M_LOOP_INIT_READ,
  M_LOOP_SLEEP,
  M_LOOP_SCAN_SEND,
  M_LOOP_SCAN_READ,
  M_LOOP_READ_TAIL,
  M_LOOP_POST_FRAME_SLEEP,
  M_LOOP_LIFT_STOP_SCAN,
  M_LOOP_RECOVER_DRAIN,
  M_LOOP_RECOVER_SLEEP,
  M_LOOP_RECOVER_DRAIN_AGAIN,
  M_LOOP_NUM_STATES,
};

static void
m_press_reset (FpDeviceCs9711 *self)
{
  self->finger_on = FALSE;
  self->settled = FALSE;
  self->submitted = FALSE;
  self->lifted = FALSE;
  self->frames_in_press = 0;
  self->have_best = FALSE;
  self->best_cost = 1e9;
  self->best_blank = 1.0;
  self->best_std = 0.0;
  self->first_blank = 1.0;
  self->first_std = 0.0;
  self->touch_ms = 0;
  self->frame_ms = 0;
}

/* End loop without sending an idle SLEEP (sending 0x02 while idle makes some
 * CS9711 units disconnect and re-enumerate on USB ~1 s later). */
static void
m_loop_finish (FpiSsm *ssm, FpDevice *dev)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);

  self->need_init = TRUE;
  fpi_ssm_mark_completed (ssm);
}

static void
m_loop_bad_read (FpiSsm *ssm, FpDevice *dev, GError *error)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);

  if (self->deactivating)
    {
      g_clear_error (&error);
      m_loop_finish (ssm, dev);
      return;
    }

  if (++self->bad_reads >= CS9711_MAX_BAD_READS)
    {
      self->need_init = TRUE;
      fpi_ssm_mark_failed (ssm, error);
      return;
    }

  fp_warn ("Bad read from CS9711 (%s), recovering (%u/%u)",
           error->message, self->bad_reads, CS9711_MAX_BAD_READS);
  g_clear_error (&error);
  self->drain_reads = 0;
  fpi_ssm_jump_to_state (ssm, M_LOOP_RECOVER_DRAIN);
}

static int
m_scan_submit_image (FpiSsm        *ssm,
                     FpImageDevice *dev,
                     const guint8  *frame)
{
  FpImage *img;

  img = fp_image_new (CS9711_WIDTH, CS9711_HEIGHT);
  if (img == NULL)
    {
      fpi_ssm_mark_failed (ssm, g_error_new (FP_DEVICE_ERROR,
                                             FP_DEVICE_ERROR_GENERAL,
                                             "Failed to allocate FpImage"));
      return 1;
    }

  for (gsize y = 0; y < CS9711_SENSOR_HEIGHT; y++)
    for (gsize x = 0; x < CS9711_SENSOR_WIDTH; x++)
      {
        gsize dy = y / 2;
        gsize dx = x * 2 + (y % 2);
        img->data[dy * CS9711_WIDTH + dx] = frame[y * CS9711_SENSOR_WIDTH + x];
      }

  img->flags = FPI_IMAGE_PARTIAL;
  fpi_image_device_image_captured (dev, img);
  return 0;
}

static void
m_loop_init_send_cb (FpiUsbTransfer *transfer,
                     FpDevice       *dev,
                     gpointer        user_data,
                     GError         *error)
{
  if (error)
    m_loop_bad_read (transfer->ssm, dev, error);
  else
    fpi_ssm_next_state (transfer->ssm);
}

static void
m_loop_init_read_cb (FpiUsbTransfer *transfer,
                     FpDevice       *dev,
                     gpointer        user_data,
                     GError         *error)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);
  const guint8 expected[] = CS9711_FP_CMD_STATE_RESULT_EXPECTED;

  if (self->deactivating)
    {
      g_clear_error (&error);
      m_loop_finish (transfer->ssm, dev);
      return;
    }
  if (error)
    {
      m_loop_bad_read (transfer->ssm, dev, error);
      return;
    }
  if (transfer->actual_length != CS9711_FP_CMD_LEN_1)
    {
      m_loop_bad_read (transfer->ssm, dev,
                       g_error_new (FP_DEVICE_ERROR, FP_DEVICE_ERROR_DATA_INVALID,
                                    "expected %d-byte INIT reply, got %lu",
                                    CS9711_FP_CMD_LEN_1,
                                    (unsigned long) transfer->actual_length));
      return;
    }
  if (memcmp (transfer->buffer, expected, CS9711_FP_CMD_LEN_1) != 0)
    fp_warn ("Unexpected loop INIT response, continuing");

  self->need_init = FALSE;
  fpi_ssm_next_state (transfer->ssm);
}

static void
m_loop_scan_send_cb (FpiUsbTransfer *transfer,
                     FpDevice       *dev,
                     gpointer        user_data,
                     GError         *error)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);

  if (self->deactivating)
    {
      g_clear_error (&error);
      m_loop_finish (transfer->ssm, dev);
      return;
    }
  if (error)
    {
      m_loop_bad_read (transfer->ssm, dev, error);
      return;
    }
  self->scan_armed = TRUE;
  fpi_ssm_next_state (transfer->ssm);
}

static void
m_loop_lift_submit_and_finish (FpiSsm *ssm, FpDevice *dev)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);

  self->lifted = TRUE;
  if (!self->submitted)
    {
      self->submitted = TRUE;
      if (self->have_best && frame_passes_quality (dev, self->best_blank, self->best_std))
        {
          fp_dbg ("Submitting settled best frame at lift (blank=%.1f%%, std=%.1f, %" G_GINT64_FORMAT " ms)",
                  self->best_blank * 100.0, self->best_std, now_ms () - self->touch_ms);
          if (m_scan_submit_image (ssm, FP_IMAGE_DEVICE (dev), self->best_frame) != 0)
            return;
        }
      else if (!self->have_best && frame_passes_quality (dev, self->first_blank, self->first_std))
        {
          fp_dbg ("Submitting quick-tap frame 1 at lift (blank=%.1f%%, std=%.1f)",
                  self->first_blank * 100.0, self->first_std);
          if (m_scan_submit_image (ssm, FP_IMAGE_DEVICE (dev), self->first_frame) != 0)
            return;
        }
      else
        {
          fp_dbg ("Rejecting low-quality/partial touch (blank=%.1f%%, std=%.1f)",
                  (self->have_best ? self->best_blank : self->first_blank) * 100.0,
                  self->have_best ? self->best_std : self->first_std);
          fpi_image_device_retry_scan (FP_IMAGE_DEVICE (dev), FP_DEVICE_RETRY_CENTER_FINGER);
        }
    }

  m_loop_finish (ssm, dev);
}

static void
m_loop_lift_stop_cb (FpiUsbTransfer *transfer,
                     FpDevice       *dev,
                     gpointer        user_data,
                     GError         *error)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);
  FpiSsm *ssm = transfer->ssm;

  self->scan_armed = FALSE;
  if (error)
    {
      fp_dbg ("Post-lift SLEEP returned: %s", error->message);
      g_clear_error (&error);
    }

  if (self->deactivating)
    {
      m_loop_finish (ssm, dev);
      return;
    }

  m_loop_lift_submit_and_finish (ssm, dev);
}

static void
m_loop_frame_cb (FpiUsbTransfer *transfer,
                 FpDevice       *dev,
                 gpointer        user_data,
                 GError         *error)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);
  FpiSsm *ssm = transfer->ssm;

  if (self->deactivating)
    {
      g_clear_error (&error);
      if (self->scan_armed)
        fpi_ssm_jump_to_state (ssm, M_LOOP_LIFT_STOP_SCAN);
      else
        m_loop_finish (ssm, dev);
      return;
    }

  /* Timeout during lift-poll means finger has lifted. Send SLEEP (0x02) to
   * disarm the timed-out SCAN so the next INIT never receives a stale 8KB frame. */
  if (g_error_matches (error, G_USB_DEVICE_ERROR, G_USB_DEVICE_ERROR_TIMED_OUT) &&
      self->finger_on)
    {
      g_clear_error (&error);
      fp_dbg ("Finger lifted after %u frames; disarming SCAN", self->frames_in_press);
      if (self->scan_armed)
        fpi_ssm_jump_to_state (ssm, M_LOOP_LIFT_STOP_SCAN);
      else
        m_loop_lift_submit_and_finish (ssm, dev);
      return;
    }

  if (error)
    {
      if (g_error_matches (error, G_IO_ERROR, G_IO_ERROR_CANCELLED))
        {
          g_clear_error (&error);
          if (self->scan_armed)
            fpi_ssm_jump_to_state (ssm, M_LOOP_LIFT_STOP_SCAN);
          else
            m_loop_finish (ssm, dev);
        }
      else
        {
          m_loop_bad_read (ssm, dev, error);
        }
      return;
    }

  if (transfer->actual_length != CS9711_FP_RECV_LEN_1)
    {
      m_loop_bad_read (ssm, dev,
                       g_error_new (FP_DEVICE_ERROR, FP_DEVICE_ERROR_DATA_INVALID,
                                    "expected %d image bytes, got %lu",
                                    CS9711_FP_RECV_LEN_1,
                                    (unsigned long) transfer->actual_length));
      return;
    }

  memcpy (self->image_buffer, transfer->buffer, CS9711_FP_RECV_LEN_1);
  self->frame_ms = now_ms ();
  fpi_ssm_next_state (ssm);
}

static void
m_loop_tail_cb (FpiUsbTransfer *transfer,
                FpDevice       *dev,
                gpointer        user_data,
                GError         *error)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);
  FpiSsm *ssm = transfer->ssm;

  if (self->deactivating)
    {
      g_clear_error (&error);
      m_loop_finish (ssm, dev);
      return;
    }
  if (error)
    {
      m_loop_bad_read (ssm, dev, error);
      return;
    }
  if (transfer->actual_length != CS9711_FP_RECV_LEN_2)
    {
      m_loop_bad_read (ssm, dev,
                       g_error_new (FP_DEVICE_ERROR, FP_DEVICE_ERROR_DATA_INVALID,
                                    "expected %d tail bytes, got %lu",
                                    CS9711_FP_RECV_LEN_2,
                                    (unsigned long) transfer->actual_length));
      return;
    }

  memcpy (self->image_buffer + CS9711_FP_RECV_LEN_1, transfer->buffer, CS9711_FP_RECV_LEN_2);
  fpi_ssm_next_state (ssm);
}

static void
m_loop_frame_done (FpiSsm *ssm, FpDevice *dev)
{
  FpImageDevice *image_device = FP_IMAGE_DEVICE (dev);
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);
  double blank = 1.0, stddev = 0.0;
  double mad, cost;

  frame_quality_metrics (self->image_buffer, &blank, &stddev);

  if (!self->finger_on)
    {
      self->finger_on = TRUE;
      self->frames_in_press = 1;
      self->touch_ms = self->frame_ms;
      memcpy (self->first_frame, self->image_buffer, CS9711_FRAME_SIZE);
      self->first_blank = blank;
      self->first_std = stddev;
      memcpy (self->prev_frame, self->image_buffer, CS9711_FRAME_SIZE);
      fp_dbg ("Frame 1 (landing): blank=%.1f%%, std=%.1f", blank * 100.0, stddev);
      fpi_image_device_report_finger_status (image_device, TRUE);
      fpi_ssm_jump_to_state (ssm, M_LOOP_INIT_SEND);
      return;
    }

  self->frames_in_press++;
  if (self->submitted || self->settled)
    {
      /* Already decided this press; keep polling until finger lifts. */
      fpi_ssm_jump_to_state (ssm, M_LOOP_INIT_SEND);
      return;
    }

  mad = frame_mad (self->prev_frame, self->image_buffer);
  memcpy (self->prev_frame, self->image_buffer, CS9711_FRAME_SIZE);

  /* Combined cost prefers low blank area (full contact) and low frame-to-frame motion */
  cost = mad + blank * 45.0;
  fp_dbg ("Frame %u: mad=%.1f, blank=%.1f%%, std=%.1f, cost=%.1f",
          self->frames_in_press, mad, blank * 100.0, stddev, cost);

  if (!self->have_best || cost < self->best_cost)
    {
      memcpy (self->best_frame, self->image_buffer, CS9711_FRAME_SIZE);
      self->best_cost = cost;
      self->best_blank = blank;
      self->best_std = stddev;
      self->have_best = TRUE;
    }

  /* Fast settle: frame 2+ is already ~170ms after first touch. Accept immediately
   * if full-contact & crisp, or if two consecutive frames agree. */
  gboolean fast_settled = (blank <= CS9711_SETTLE_MAX_BLANK &&
                           stddev >= CS9711_ENROLL_MIN_STD &&
                           (self->frames_in_press >= 2 && (mad < CS9711_SETTLE_MAD || blank <= 0.08)));

  if (fast_settled || self->frames_in_press >= CS9711_SETTLE_MAX_FRAMES)
    {
      if (fast_settled)
        {
          memcpy (self->best_frame, self->image_buffer, CS9711_FRAME_SIZE);
          self->best_blank = blank;
          self->best_std = stddev;
          self->have_best = TRUE;
        }

      if (fpi_device_get_current_action (dev) == FPI_DEVICE_ACTION_ENROLL)
        {
          /* Wait for lift during enrollment so stages don't auto-advance while finger is down */
          self->settled = TRUE;
        }
      else
        {
          self->submitted = TRUE;
          if (frame_passes_quality (dev, self->best_blank, self->best_std))
            {
              fp_dbg ("Submitting frame %u (blank=%.1f%%, std=%.1f, %" G_GINT64_FORMAT " ms after touch)",
                      self->frames_in_press, self->best_blank * 100.0, self->best_std,
                      self->frame_ms - self->touch_ms);
              if (m_scan_submit_image (ssm, image_device, self->best_frame) != 0)
                return;
            }
          else
            {
              fp_dbg ("Settled frame too blank/flat (blank=%.1f%%, std=%.1f), asking retry",
                      self->best_blank * 100.0, self->best_std);
              fpi_image_device_retry_scan (image_device, FP_DEVICE_RETRY_CENTER_FINGER);
            }
        }
    }

  fpi_ssm_jump_to_state (ssm, M_LOOP_INIT_SEND);
}

static void
m_loop_post_sleep_cb (FpiUsbTransfer *transfer,
                      FpDevice       *dev,
                      gpointer        user_data,
                      GError         *error)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);
  FpiSsm *ssm = transfer->ssm;

  if (self->deactivating)
    {
      g_clear_error (&error);
      m_loop_finish (ssm, dev);
      return;
    }
  if (error)
    {
      m_loop_bad_read (ssm, dev, error);
      return;
    }

  self->scan_armed = FALSE;
  self->need_init = TRUE;
  self->first_scan = FALSE;
  self->bad_reads = 0;
  m_loop_frame_done (ssm, dev);
}

static void
m_loop_drain_cb (FpiUsbTransfer *transfer,
                 FpDevice       *dev,
                 gpointer        user_data,
                 GError         *error)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);
  FpiSsm *ssm = transfer->ssm;

  if (self->deactivating)
    {
      g_clear_error (&error);
      m_loop_finish (ssm, dev);
      return;
    }
  if (!error)
    {
      fp_dbg ("Drained %lu stale bytes in loop recovery", (unsigned long) transfer->actual_length);
      if (++self->drain_reads < CS9711_MAX_DRAIN_READS)
        {
          fpi_ssm_jump_to_state (ssm, fpi_ssm_get_cur_state (ssm));
          return;
        }
    }
  else if (!g_error_matches (error, G_USB_DEVICE_ERROR, G_USB_DEVICE_ERROR_TIMED_OUT))
    {
      fp_dbg ("Loop drain ended with: %s", error->message);
    }
  g_clear_error (&error);

  if (fpi_ssm_get_cur_state (ssm) == M_LOOP_RECOVER_DRAIN)
    {
      fpi_ssm_next_state (ssm);
    }
  else
    {
      self->need_init = TRUE;
      self->first_scan = FALSE;
      fpi_ssm_jump_to_state (ssm, M_LOOP_INIT_SEND);
    }
}

static void
m_loop_recover_sleep_cb (FpiUsbTransfer *transfer,
                         FpDevice       *dev,
                         gpointer        user_data,
                         GError         *error)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);

  self->scan_armed = FALSE;
  g_clear_error (&error);
  self->drain_reads = 0;
  fpi_ssm_next_state (transfer->ssm);
}

static void
m_loop_state (FpiSsm *ssm, FpDevice *dev)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);
  int st = fpi_ssm_get_cur_state (ssm);

  if (self->deactivating &&
      st != M_LOOP_INIT_SEND &&
      st != M_LOOP_INIT_READ &&
      st != M_LOOP_READ_TAIL &&
      st != M_LOOP_POST_FRAME_SLEEP &&
      st != M_LOOP_LIFT_STOP_SCAN)
    {
      m_loop_finish (ssm, dev);
      return;
    }

  switch (st)
    {
    case M_LOOP_INIT_SEND:
      if (!self->need_init)
        {
          fpi_ssm_jump_to_state (ssm, M_LOOP_SLEEP);
          break;
        }
      usb_send_out (dev, ssm, CS9711_FP_CMD_TYPE_INIT, m_loop_init_send_cb, NULL);
      break;

    case M_LOOP_INIT_READ:
      /* Never pass cancellable on INIT read to avoid USB re-enumeration */
      usb_read_in (dev, ssm, CS9711_FP_RECV_LEN_MAX, CS9711_DEFAULT_WAIT_TIMEOUT,
                   NULL, m_loop_init_read_cb, NULL);
      break;

    case M_LOOP_SLEEP:
      fpi_ssm_next_state_delayed (ssm, CS9711_DEFAULT_RESET_SLEEP);
      break;

    case M_LOOP_SCAN_SEND:
      usb_send_out (dev, ssm, CS9711_FP_CMD_TYPE_SCAN, m_loop_scan_send_cb, NULL);
      break;

    case M_LOOP_SCAN_READ:
      usb_read_in (dev, ssm, CS9711_FP_RECV_LEN_1,
                   self->finger_on ? CS9711_LIFT_POLL_TIMEOUT : 0,
                   self->cancellable, m_loop_frame_cb, NULL);
      break;

    case M_LOOP_READ_TAIL:
      usb_read_in (dev, ssm, CS9711_FP_RECV_LEN_MAX, CS9711_DEFAULT_WAIT_TIMEOUT,
                   NULL, m_loop_tail_cb, NULL);
      break;

    case M_LOOP_POST_FRAME_SLEEP:
      usb_send_out (dev, ssm, CS9711_FP_CMD_TYPE_SLEEP, m_loop_post_sleep_cb, NULL);
      break;

    case M_LOOP_LIFT_STOP_SCAN:
      usb_send_out (dev, ssm, CS9711_FP_CMD_TYPE_SLEEP, m_loop_lift_stop_cb, NULL);
      break;

    case M_LOOP_RECOVER_DRAIN:
    case M_LOOP_RECOVER_DRAIN_AGAIN:
      usb_read_in (dev, ssm, CS9711_FP_RECV_LEN_MAX, CS9711_DRAIN_TIMEOUT,
                   NULL, m_loop_drain_cb, NULL);
      break;

    case M_LOOP_RECOVER_SLEEP:
      usb_send_out (dev, ssm, CS9711_FP_CMD_TYPE_SLEEP, m_loop_recover_sleep_cb, NULL);
      break;

    default:
      g_assert_not_reached ();
    }
}

static void
m_loop_complete (FpiSsm *ssm, FpDevice *dev, GError *error)
{
  FpImageDevice *image_device = FP_IMAGE_DEVICE (dev);
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);
  gboolean lifted = self->lifted;

  self->loop_ssm = NULL;
  m_press_reset (self);

  if (self->deactivating)
    {
      self->deactivating = FALSE;
      fpi_image_device_deactivate_complete (image_device, error);
    }
  else if (error)
    {
      fpi_image_device_session_error (image_device, error);
    }
  else if (lifted)
    {
      fpi_image_device_report_finger_status (image_device, FALSE);
    }
}

/************************** ImageDevice impl. *************************************/

static void
dev_activate (FpImageDevice *dev)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);

  self->deactivating = FALSE;
  self->need_init = FALSE;
  self->scan_armed = FALSE;
  self->first_scan = TRUE;
  self->init_retries = 0;
  self->bad_reads = 0;
  self->drain_reads = 0;
  m_press_reset (self);
  g_clear_object (&self->cancellable);
  self->cancellable = g_cancellable_new ();

  self->init_ssm = fpi_ssm_new (FP_DEVICE (dev), m_init_state, M_INIT_STATE_COUNT);
  fpi_ssm_start (self->init_ssm, m_init_complete);
}

static void
dev_deactivate (FpImageDevice *dev)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);

  self->deactivating = TRUE;
  if (!self->loop_ssm)
    {
      self->deactivating = FALSE;
      fpi_image_device_deactivate_complete (dev, NULL);
    }
  else if (fpi_ssm_get_cur_state (self->loop_ssm) == M_LOOP_SLEEP)
    {
      fpi_ssm_cancel_delayed_state_change (self->loop_ssm);
      m_loop_finish (self->loop_ssm, FP_DEVICE (dev));
    }
  else if (fpi_ssm_get_cur_state (self->loop_ssm) == M_LOOP_INIT_SEND ||
           fpi_ssm_get_cur_state (self->loop_ssm) == M_LOOP_INIT_READ ||
           fpi_ssm_get_cur_state (self->loop_ssm) == M_LOOP_READ_TAIL ||
           fpi_ssm_get_cur_state (self->loop_ssm) == M_LOOP_POST_FRAME_SLEEP ||
           fpi_ssm_get_cur_state (self->loop_ssm) == M_LOOP_LIFT_STOP_SCAN)
    {
      /* Let short in-flight control/tail transfer complete cleanly before finishing */
    }
  else
    {
      g_cancellable_cancel (self->cancellable);
    }
}

static void
dev_change_state (FpImageDevice *dev, FpiImageDeviceState state)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);

  if (state != FPI_IMAGE_DEVICE_STATE_AWAIT_FINGER_ON)
    return;

  if (self->loop_ssm)
    {
      g_warning ("CS9711 press loop already active");
      return;
    }

  m_press_reset (self);
  self->bad_reads = 0;
  self->loop_ssm = fpi_ssm_new (FP_DEVICE (dev), m_loop_state, M_LOOP_NUM_STATES);
  fpi_ssm_start (self->loop_ssm, m_loop_complete);
}

static void
dev_open (FpImageDevice *dev)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);
  GError *error = NULL;

  g_usb_device_claim_interface (fpi_device_get_usb_device (FP_DEVICE (dev)), 0, 0, &error);
  memset (self->image_buffer, 0, CS9711_FRAME_SIZE);
  fpi_image_device_open_complete (dev, error);
}

static void
dev_close (FpImageDevice *dev)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);
  GError *error = NULL;

  g_clear_object (&self->cancellable);
  g_usb_device_release_interface (fpi_device_get_usb_device (FP_DEVICE (dev)),
                                  0, 0, &error);
  fpi_image_device_close_complete (dev, error);
}

static const FpIdEntry id_table[] = {
  { .vid = 0x2541,  .pid = 0x0236, },
  { .vid = 0x2541,  .pid = 0x9711, },
  { .vid = 0, .pid = 0, .driver_data = 0 },
};

static void
fpi_device_cs9711_init (FpDeviceCs9711 *self)
{
}

static void
fpi_device_cs9711_class_init (FpDeviceCs9711Class *klass)
{
  FpDeviceClass *dev_class = FP_DEVICE_CLASS (klass);
  FpImageDeviceClass *img_class = FP_IMAGE_DEVICE_CLASS (klass);

  g_assert ((CS9711_FRAME_SIZE) == (CS9711_FP_RECV_LEN_1 + CS9711_FP_RECV_LEN_2));

  dev_class->id = "cs9711";
  dev_class->full_name = "Chipsailing CS9711Fingprint";
  dev_class->type = FP_DEVICE_TYPE_USB;
  dev_class->id_table = id_table;
  dev_class->scan_type = FP_SCAN_TYPE_PRESS;
  dev_class->nr_enroll_stages = 15;

  /* CS9711 waits in low-power hardware touch-detect mode and does not overheat
   * during indefinite lock-screen identify sessions. Disable libfprint's
   * default 180s software timer model (FP_DEVICE_ERROR_TOO_HOT). */
  dev_class->temp_hot_seconds = -1;

  img_class->algorithm = FPI_PRINT_SIGFM;
  img_class->img_open = dev_open;
  img_class->img_close = dev_close;
  img_class->activate = dev_activate;
  img_class->deactivate = dev_deactivate;
  img_class->change_state = dev_change_state;

  /* Calibrated against real CS9711 3-finger cross-validation with Revo V5
   * RootSIFT + Spatial-Exclusion Rigid + Dense Ridge NCC + Sharpness matcher:
   * impostor max across 600 cross-finger pairs = 22, genuine settled = 42..3500. */
  img_class->score_threshold = 42;

  img_class->img_width = CS9711_WIDTH;
  img_class->img_height = CS9711_HEIGHT;
}
