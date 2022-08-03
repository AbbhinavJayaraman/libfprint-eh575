/*
 * Egis Technology Inc. (aka. LighTuning) 057e driver for libfprint
 * Copyright (C) 2022 Nils Schötteler <schoetni1@gmail.com>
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

/*
 * As the driver is configured, it needs a long swipe of the whole fingertip to produce a good image.
 * It can be configured by changeing the values of EGIS057e_CONSECUTIVE_CAPTURES and EGIS057e_CAPTURE_DELAY.
 */

#define FP_COMPONENT "egis057e"

#include "egis057e.h"
#include "drivers_api.h"

/*
 * ==================== Basic definitions ====================
 */

/* Struct to share data across lifecycle */
struct _FpDeviceEgis057E
{
  FpImageDevice   parent;

  gboolean        running;
  gboolean        stop;

  GSList         *strips;
  gsize           strips_len;


  const Packet   *pkt_array;
  int             pkt_array_len;
  int             current_index;
  int             img_without_finger_in_row;
  
  int             burst_index;
};

// Helper State machine
// Sends all packages in pkt_array to the Sensor
enum packet_ssm_states {
  PACKET_SSM_REQ, // Sends Package at current_index
  PACKET_SSM_RESP, // Recieves Response and increments current_index
  PACKET_SSM_LOOP, // if current_index == pkt_array_len: to next state; else: loops to PACKET_SSM_REQ
  PACKET_SSM_DONE // final State, SSM finishes
};

// State machine for Initilisation
// State names base on wild guess on what everything does
enum inti_ssm_states {
  SSM_PRE_BURST,
  SSM_FIRST_BURST_REQ,
  SSM_FIRST_BURST_RESP,
  SSM_BETWEEN_BURST,
  SSM_SECOND_BURST_REQ,
  SSM_SECOND_BURST_RESP,
  SSM_POST_BURST,
  SSM_INIT_DONE
};

// State machine for getting img from Sensor
enum img_ssm_states {
  IMG_SSM_FINGER_REQ,
  IMG_SSM_FINGER_RESP,
  IMG_SSM_PRE_FIRST_IMAGE,
  IMG_SSM_FIRST_IMAGE_REQ,
  IMG_SSM_FIRST_IMAGE_RESP, 
  IMG_SSM_PRE_REPEAT_IMAGE, 
  IMG_SSM_REPEAT_IMAGE_REQ, 
  IMG_SSM_REPEAT_IMAGE_RESP, 
  IMG_SSM_POST_REPEAT,      
  IMG_SSM_PROCESS_DATA,     
  IMG_SSM_FREE_DATA,
  IMG_SSM_DONE              
};

G_DECLARE_FINAL_TYPE (FpDeviceEgis057E, fpi_device_egis057e, FPI, DEVICE_EGIS057E, FpImageDevice);
G_DEFINE_TYPE (FpDeviceEgis057E, fpi_device_egis057e, FP_TYPE_IMAGE_DEVICE);

static unsigned char
egis_get_pixel (struct fpi_frame_asmbl_ctx *ctx, struct fpi_frame *frame, unsigned int x, unsigned int y)
{
  return frame->data[x + y * ctx->frame_width];
}

static struct fpi_frame_asmbl_ctx assembling_ctx = {
  .frame_width = EGIS057E_IMGWIDTH,
  .frame_height = EGIS057E_RFMGHEIGHT,
  .image_width = (EGIS057E_IMGWIDTH / 3) * 4,   /* PIXMAN expects width/stride to be multiple of 4 */
  .get_pixel = egis_get_pixel,
};

/*
 * ==================== Data processing ====================
 */

/* finger_present checks in software if there is a finger in the frame or not.
 * The sensor has also some kind of dedection hardware, but it is not always reliabel.
 * This function sums the square of the differece between neighbouring pixels. With no Finger on the Sensor this value is between 25 and 125.
 * With a Finger on the Sensor it is from 125 to 400.
 * If the value is over EGIS057E_MIN_SD the function returns true, otherwise false. */
static gboolean
finger_present (FpiUsbTransfer *transfer)
{
  unsigned char *buffer = transfer->buffer;
  int length = transfer->actual_length;

  double variance = 0;


  for (size_t i = 1; i < length; i++)
    variance += (buffer[i] - buffer[i - 1]) * (buffer[i] - buffer[i - 1]);
  variance /= length;

  fp_dbg ("%f", variance);


  return variance > EGIS057E_MIN_SD && variance < EGIS057E_MAX_SD;
}

/* function borrowed from elan.c driver "elan_process_frame_linear" to make the stitching easier */
static void
process_frame_linear (unsigned char *raw_frame, GSList ** frames)
{
  unsigned int frame_size = assembling_ctx.frame_width * assembling_ctx.frame_height;
  struct fpi_frame *frame = g_malloc (frame_size + sizeof (struct fpi_frame));

  unsigned short min = 0xffff, max = 0;

  for (int i = 0; i < frame_size; i++)
    {
      if (raw_frame[i] < min)
        min = raw_frame[i];
      if (raw_frame[i] > max)
        max = raw_frame[i];
    }

  g_assert (max != min);

  unsigned short px;

  for (int i = 0; i < frame_size; i++)
    {
      px = raw_frame[i];
      px = (px - min) * 0xff / (max - min);
      frame->data[i] = (unsigned char) px;
    }

  *frames = g_slist_prepend (*frames, frame);
}

/*Processes the frames to a Image*/
static void
process_imgs (FpiSsm *ssm, FpDevice *dev)
{
  FpImageDevice *img_self = FP_IMAGE_DEVICE (dev);
  FpDeviceEgis057E *self = FPI_DEVICE_EGIS057E (dev);

  FpiImageDeviceState state;

  g_object_get (dev, "fpi-image-device-state", &state, NULL);
  if (state == FPI_IMAGE_DEVICE_STATE_CAPTURE)
    {
      if (!self->stop)
        {
          g_autoptr(FpImage) img = NULL;
          self->strips = g_slist_reverse (self->strips);
          fpi_do_movement_estimation (&assembling_ctx, self->strips);

          img = fpi_assemble_frames (&assembling_ctx, self->strips);
          img->flags |= (FPI_IMAGE_COLORS_INVERTED | FPI_IMAGE_PARTIAL);

          FpImage *resizedImage = fpi_image_resize (img, EGIS057E_RESIZE, EGIS057E_RESIZE);

          fpi_image_device_image_captured (img_self, resizedImage);
        }

      fpi_image_device_report_finger_status (img_self, FALSE);
    }
}

/*
 * ==================== IO ====================
 */

static void
burst_resp_init (FpiUsbTransfer *transfer, FpDevice *dev, gpointer user_data, GError *error)
{
  FpDeviceEgis057E *self = FPI_DEVICE_EGIS057E (dev);
  // error handling
  if(error)
    {
      fp_dbg ("Error occurred in init");
      fpi_ssm_mark_failed (transfer->ssm, error);

      return;
    }

  // transfer->buffer has a picture in it, that can be used as background.

  self->burst_index++;
  if(self->burst_index < 5){
    if(fpi_ssm_get_cur_state(transfer->ssm) == SSM_FIRST_BURST_RESP)
      fpi_ssm_jump_to_state(transfer->ssm, SSM_FIRST_BURST_REQ);
    else
      fpi_ssm_jump_to_state(transfer->ssm, SSM_SECOND_BURST_REQ);
  }
  else {
    self->burst_index = 0;
    fpi_ssm_next_state(transfer->ssm);
  }
}
  
static void
resp_finger_present (FpiUsbTransfer *transfer, FpDevice *dev, gpointer user_data, GError *error)
{
  // error handling
  if(error)
    {
      fpi_ssm_mark_failed (transfer->ssm, error);
      return;
    }

  if(transfer->buffer[5] <= 0x03) // if value is less then 0x01 then there is no finger on the sensor -> jump back with a little delay
    fpi_ssm_jump_to_state_delayed (transfer->ssm, IMG_SSM_FINGER_REQ, 10);
  else // value is bigger then 0x01 -> finger present, capture frames
    fpi_ssm_next_state (transfer->ssm);
}

static void
resp_image (FpiUsbTransfer *transfer, FpDevice *dev, gpointer user_data, GError *error)
{
  FpImageDevice *img_self = FP_IMAGE_DEVICE (dev);
  FpDeviceEgis057E *self = FPI_DEVICE_EGIS057E (dev);

  // error handling
  if(error)
    {
      fpi_ssm_mark_failed (transfer->ssm, error);
      return;
    }

  // check if finger is presen in the frame
  if(!finger_present (transfer))
    {
      self->img_without_finger_in_row += 1;
      // Many images in a row without a finger -> Finger probably not on Sensor -> Clear images of finger taken previously
      if(self->img_without_finger_in_row > EGIS057E_MAX_CAPTURES_WITHOUT_FINGER_IN_ROW)
        {
          fp_dbg ("To many images without Finger.");
          fpi_image_device_report_finger_status (img_self, FALSE);
          g_slist_free_full (self->strips, g_free);
          self->strips_len = 0;
          self->strips = NULL;
          fpi_ssm_jump_to_state (transfer->ssm, IMG_SSM_POST_REPEAT); // end imges in row and wait till finger is on sensor again
          return;
        }
      fpi_image_device_report_finger_status (img_self, TRUE);

      fpi_ssm_jump_to_state (transfer->ssm, IMG_SSM_PRE_REPEAT_IMAGE);
      return;
    }
  else
    {
      // save frame to Buffer
      // process_frame_linear taken from clan.c driver, to make the job of stiching img together easier for libfprint
      process_frame_linear (transfer->buffer, &self->strips);
      self->strips_len += 1;
      self->img_without_finger_in_row = 0;
    }

  if(fpi_ssm_get_cur_state (transfer->ssm) == IMG_SSM_REPEAT_IMAGE_RESP && self->strips_len < EGIS057E_CONSECUTIVE_CAPTURES)
    fpi_ssm_jump_to_state_delayed (transfer->ssm, IMG_SSM_PRE_REPEAT_IMAGE, EGIS057E_CAPTURE_DELAY); // jump with a little delay so finger can move
  else
    fpi_ssm_next_state (transfer->ssm); // if EGIS057E_CONSECUTIVE_CAPTURES frames are captured go to processing
}

/*
 * ==================== SSM loopback ====================
 */


static void
packet_ssm_run_state (FpiSsm *ssm, FpDevice *dev)
{
  fpi_ssm_silence_debug (ssm);

  FpDeviceEgis057E *self = FPI_DEVICE_EGIS057E (dev);
  FpiUsbTransfer *transfer;

  switch(fpi_ssm_get_cur_state (ssm))
    {
    case PACKET_SSM_REQ: // sends current package
      Packet pkt = self->pkt_array[self->current_index];
      transfer = fpi_usb_transfer_new (dev);

      fpi_usb_transfer_fill_bulk_full (transfer, EGIS057E_EPOUT, pkt.sequence, pkt.length, NULL);

      transfer->ssm = ssm;
      transfer->short_is_error = TRUE;

      fpi_usb_transfer_submit (transfer, EGIS057E_TIMEOUT, NULL, fpi_ssm_usb_transfer_cb, NULL);
      break;

    case PACKET_SSM_RESP: // recevies response
      transfer = fpi_usb_transfer_new (dev);

      fpi_usb_transfer_fill_bulk (transfer, EGIS057E_EPIN, self->pkt_array[self->current_index].response_length);

      transfer->ssm = ssm;

      fpi_usb_transfer_submit (transfer, EGIS057E_TIMEOUT, NULL, fpi_ssm_usb_transfer_cb, NULL);
      self->current_index++;
      break;

    case PACKET_SSM_LOOP: // looks if it is complete
      if(self->current_index == self->pkt_array_len)
        fpi_ssm_mark_completed (ssm);
      else
        fpi_ssm_jump_to_state (ssm, PACKET_SSM_REQ);
      break;
    }
}

static void
loop_complete (FpiSsm *ssm, FpDevice *dev, GError *error)
{
  FpImageDevice *img_dev = FP_IMAGE_DEVICE (dev);
  FpDeviceEgis057E *self = FPI_DEVICE_EGIS057E (dev);

  self->running = FALSE;

  if (error)
    fpi_image_device_session_error (img_dev, error);
}

/*static void
setup_ssm_run_state (FpiSsm *ssm, FpDevice *dev)
{
  FpDeviceEgis057E *self = FPI_DEVICE_EGIS057E (dev);
  FpiUsbTransfer *transfer;

  switch(fpi_ssm_get_cur_state (ssm))
    {
    case SSM_SETUP_START:
      if (self->calibration_sequence)
        fpi_ssm_mark_completed (ssm);

      self->calibration_sequence = g_malloc (sizeof (unsigned char) * EGIS057E_IMGSIZE);

      /* this is pseudo code for the case we get harddisk storage of the bytes
         if(packet already stored){
         read data and store it into self->calibration_sequence;
         jump to done;
         }
       *//*
      fpi_ssm_next_state (ssm);
      break;

    case SSM_PRE_CALIBRATION_BYTES:
      FpiSsm *child_ssm;

      self->pkt_array = EGIS057E_GET_CALIBRATION_BYTES_PACKETS;
      self->pkt_array_len = G_N_ELEMENTS (EGIS057E_GET_CALIBRATION_BYTES_PACKETS);
      self->current_index = 0;
      child_ssm = fpi_ssm_new (FP_DEVICE (dev), packet_ssm_run_state, PACKET_SSM_DONE);
      fpi_ssm_start_subsm (ssm, child_ssm);
      break;

    case SSM_GET_CALIBRATION_BYTES_REQ:
      transfer = fpi_usb_transfer_new (dev);

      fpi_usb_transfer_fill_bulk_full (transfer, EGIS057E_EPOUT, (unsigned char[]){0x45, 0x47, 0x49, 0x53, 0x72, 0x14, 0xec}, 7, NULL);

      transfer->ssm = ssm;
      transfer->short_is_error = TRUE;

      fpi_usb_transfer_submit (transfer, EGIS057E_TIMEOUT, NULL, fpi_ssm_usb_transfer_cb, NULL);

      break;

    case SSM_GET_CALIBRATION_BYTES_RESP:
      transfer = fpi_usb_transfer_new (dev);

      fpi_usb_transfer_fill_bulk_full (transfer, EGIS057E_EPIN, self->calibration_sequence, EGIS057E_IMGSIZE, NULL);

      transfer->ssm = ssm;
      transfer->short_is_error = TRUE;

      fpi_usb_transfer_submit (transfer, EGIS057E_TIMEOUT, NULL, fpi_ssm_usb_transfer_cb, NULL);

      break;
    }
}
*/
static void
init_ssm_run_state (FpiSsm *ssm, FpDevice *dev)
{
  fpi_ssm_silence_debug (ssm);
  FpDeviceEgis057E *self = FPI_DEVICE_EGIS057E (dev);
  FpiUsbTransfer *transfer;
  FpiSsm *child_ssm;

  switch(fpi_ssm_get_cur_state (ssm))
    {
    case SSM_PRE_BURST:
      self->burst_index = 0;

      self->pkt_array = EGIS057E_INIT_PRE_BURST_PACKETS;
      self->pkt_array_len = G_N_ELEMENTS (EGIS057E_INIT_PRE_BURST_PACKETS);
      self->current_index = 0;
      child_ssm = fpi_ssm_new (FP_DEVICE (dev), packet_ssm_run_state, PACKET_SSM_DONE);
      fpi_ssm_start_subsm (ssm, child_ssm);
      break;

    case SSM_FIRST_BURST_REQ:
      transfer = fpi_usb_transfer_new (dev);

      fpi_usb_transfer_fill_bulk_full (transfer, EGIS057E_EPOUT, (unsigned char[]){0x45, 0x47, 0x49, 0x53, 0x64, 0x0f, 0x96}, 7, NULL);

      transfer->ssm = ssm;
      transfer->short_is_error = TRUE;

      fpi_usb_transfer_submit (transfer, EGIS057E_TIMEOUT, NULL, fpi_ssm_usb_transfer_cb, NULL);

      break;

    case SSM_FIRST_BURST_RESP:
      transfer = fpi_usb_transfer_new (dev);

      fpi_usb_transfer_fill_bulk (transfer, EGIS057E_EPIN, EGIS057E_IMGSIZE);

      transfer->ssm = ssm;
      transfer->short_is_error = TRUE;

      fpi_usb_transfer_submit (transfer, EGIS057E_TIMEOUT, NULL, burst_resp_init, NULL);
      break;

    case SSM_BETWEEN_BURST:
      self->pkt_array = EGIS057E_INIT_BETWEEN_BURST_PACKETS;
      self->pkt_array_len = G_N_ELEMENTS (EGIS057E_INIT_BETWEEN_BURST_PACKETS);
      self->current_index = 0;
      child_ssm = fpi_ssm_new (FP_DEVICE (dev), packet_ssm_run_state, PACKET_SSM_DONE);
      fpi_ssm_start_subsm (ssm, child_ssm);
      break;

    case SSM_SECOND_BURST_REQ:
      transfer = fpi_usb_transfer_new (dev);

      fpi_usb_transfer_fill_bulk_full (transfer, EGIS057E_EPOUT, (unsigned char[]){0x45, 0x47, 0x49, 0x53, 0x64, 0x0f, 0x96}, 7, NULL);

      transfer->ssm = ssm;
      transfer->short_is_error = TRUE;

      fpi_usb_transfer_submit (transfer, EGIS057E_TIMEOUT, NULL, fpi_ssm_usb_transfer_cb, NULL);
      break;

    case SSM_SECOND_BURST_RESP:
      transfer = fpi_usb_transfer_new (dev);

      fpi_usb_transfer_fill_bulk (transfer, EGIS057E_EPIN, EGIS057E_IMGSIZE);

      transfer->ssm = ssm;
      transfer->short_is_error = TRUE;

      fpi_usb_transfer_submit (transfer, EGIS057E_TIMEOUT, NULL, burst_resp_init, NULL);
      break;

    case SSM_POST_BURST:
      self->pkt_array = EGIS057E_INIT_AFTER_BURST_PACKETS;
      self->pkt_array_len = G_N_ELEMENTS (EGIS057E_INIT_AFTER_BURST_PACKETS);
      self->current_index = 0;
      child_ssm = fpi_ssm_new (FP_DEVICE (dev), packet_ssm_run_state, PACKET_SSM_DONE);
      fpi_ssm_start_subsm (ssm, child_ssm);
      break;

    default:
      g_assert_not_reached ();
    }
}

static void
img_ssm_run_state (FpiSsm *ssm, FpDevice *dev)
{
  fpi_ssm_silence_debug (ssm);

  FpDeviceEgis057E *self = FPI_DEVICE_EGIS057E (dev);
  FpiUsbTransfer *transfer;
  FpiSsm *child_ssm;

  switch(fpi_ssm_get_cur_state (ssm))
    {
    case IMG_SSM_FINGER_REQ:
      if(self->stop)
        {
          fpi_ssm_mark_completed (ssm);
          self->running = FALSE;
          fpi_image_device_deactivate_complete (FP_IMAGE_DEVICE (dev), NULL);
          return;
        }
      transfer = fpi_usb_transfer_new (dev);
      fpi_usb_transfer_fill_bulk_full (transfer, EGIS057E_EPOUT, (unsigned char[]){0x45, 0x47, 0x49, 0x53, 0x60, 0x01}, 6, NULL);
      transfer->ssm = ssm;
      transfer->short_is_error = TRUE;
      fpi_usb_transfer_submit (transfer, EGIS057E_TIMEOUT, NULL, fpi_ssm_usb_transfer_cb, NULL);
      break;

    case IMG_SSM_FINGER_RESP:
      transfer = fpi_usb_transfer_new (dev);
      fpi_usb_transfer_fill_bulk (transfer, EGIS057E_EPIN, 7);
      transfer->ssm = ssm;
      fpi_usb_transfer_submit (transfer, EGIS057E_TIMEOUT, NULL, resp_finger_present, NULL);
      break;

    case IMG_SSM_PRE_FIRST_IMAGE:
      self->pkt_array = EGIS057E_PRE_FIRST_IMAGE_PACKETS;
      self->pkt_array_len = G_N_ELEMENTS (EGIS057E_PRE_FIRST_IMAGE_PACKETS);
      self->current_index = 0;
      child_ssm = fpi_ssm_new (FP_DEVICE (dev), packet_ssm_run_state, PACKET_SSM_DONE);
      fpi_ssm_start_subsm (ssm, child_ssm);
      break;

    case IMG_SSM_FIRST_IMAGE_REQ:
      transfer = fpi_usb_transfer_new (dev);
      fpi_usb_transfer_fill_bulk_full (transfer, EGIS057E_EPOUT, (unsigned char[]){0x45, 0x47, 0x49, 0x53, 0x64, 0x0f, 0x96}, 7, NULL);
      transfer->ssm = ssm;
      transfer->short_is_error = TRUE;
      fpi_usb_transfer_submit (transfer, EGIS057E_TIMEOUT, NULL, fpi_ssm_usb_transfer_cb, NULL);
      break;

    case IMG_SSM_FIRST_IMAGE_RESP:
      transfer = fpi_usb_transfer_new (dev);
      fpi_usb_transfer_fill_bulk (transfer, EGIS057E_EPIN, EGIS057E_IMGSIZE);
      transfer->ssm = ssm;
      fpi_usb_transfer_submit (transfer, EGIS057E_TIMEOUT, NULL, resp_image, NULL);
      break;

    case IMG_SSM_PRE_REPEAT_IMAGE:
      g_assert_not_reached();
      /*self->pkt_array = EGIS057E_REPEAT_PACKETS;
      self->pkt_array_len = G_N_ELEMENTS (EGIS057E_REPEAT_PACKETS);
      self->current_index = 0;
      child_ssm = fpi_ssm_new (FP_DEVICE (dev), packet_ssm_run_state, PACKET_SSM_DONE);
      fpi_ssm_start_subsm (ssm, child_ssm);*/
      break;

    case IMG_SSM_REPEAT_IMAGE_REQ:
      transfer = fpi_usb_transfer_new (dev);
      fpi_usb_transfer_fill_bulk_full (transfer, EGIS057E_EPOUT, (unsigned char[]){0x45, 0x47, 0x49, 0x53, 0x64, 0x14, 0xec}, 7, NULL);
      transfer->ssm = ssm;
      transfer->short_is_error = TRUE;
      fpi_usb_transfer_submit (transfer, EGIS057E_TIMEOUT, NULL, fpi_ssm_usb_transfer_cb, NULL);
      break;

    case IMG_SSM_REPEAT_IMAGE_RESP:
      transfer = fpi_usb_transfer_new (dev);
      fpi_usb_transfer_fill_bulk (transfer, EGIS057E_EPIN, 5356);
      transfer->ssm = ssm;
      fpi_usb_transfer_submit (transfer, EGIS057E_TIMEOUT, NULL, resp_image, NULL);
      break;

    case IMG_SSM_POST_REPEAT:
      self->pkt_array = EGIS057E_POST_REPEAT_PACKETS;
      self->pkt_array_len = G_N_ELEMENTS (EGIS057E_POST_REPEAT_PACKETS);
      self->current_index = 0;
      child_ssm = fpi_ssm_new (FP_DEVICE (dev), packet_ssm_run_state, PACKET_SSM_DONE);
      fpi_ssm_start_subsm (ssm, child_ssm);
      break;

    case IMG_SSM_PROCESS_DATA:
      if(self->strips_len != 0) // if nothing in buffer do not process imges
        process_imgs (ssm, dev);
      fpi_ssm_jump_to_state (ssm, IMG_SSM_FINGER_REQ);
      break;

    case IMG_SSM_FREE_DATA:
      g_slist_free_full (g_steal_pointer (&self->strips), g_free);
      self->strips_len = 0;
      break;

    default:
      g_assert_not_reached ();
    }
}


/*
 * ==================== Top-level command callback & meta-data ====================
 */

static void
dev_init_done (FpiSsm *ssm, FpDevice *dev, GError *error)
{
  FpImageDevice *img_dev = FP_IMAGE_DEVICE (dev);

  fp_dbg ("EGIS INIT DONE");
  fpi_image_device_open_complete (img_dev, error);
}

/*static void
dev_setup_done (FpiSsm *ssm, FpDevice *dev, GError *error)
{
  FpDeviceEgis057e *self = FPI_DEVICE_EGIS057e (dev);

  if(error || !self->calibration_sequence)
    {
      fp_dbg ("Error occurred in setup phase");
      g_clear_pointer (&self->calibration_sequence, g_free);

      fpi_image_device_open_complete (FP_IMAGE_DEVICE (dev), error);
      return;
    }

  /* Because we get the calibration_sequence every time there are cases that it is broken.
     In that case the last (I think up to ~300) bytes are the same. I my testing it is 0x3f or in ascii '?'.
     If the calibration_sequence ends on at least 100 (arbitrary amount) of the same byte, we discard it and
     ask the user to retry in some time. (this should be fixed when storage is implemented)
   *//*

  unsigned char last_byte = self->calibration_sequence[EGIS057E_IMGSIZE - 1];
  gboolean cal_broken = TRUE;

  for(int i = EGIS057E_IMGSIZE - 2; i > EGIS057E_IMGSIZE - 100; i--)
    {
      if(self->calibration_sequence[i] != last_byte)
        {
          cal_broken = FALSE;
          break;
        }
    }
  if(cal_broken)
    {
      fp_dbg ("Setup calibration package is broken, retry in some time.");
      g_clear_pointer (&self->calibration_sequence, g_free);

      fpi_image_device_open_complete (FP_IMAGE_DEVICE (dev), g_error_new_literal (G_IO_ERROR, G_IO_ERROR_CANCELLED, "Setup calibration package broken, retry later"));
      return;
    }


  fp_dbg ("EGIS SETUP SSM DONE");
  FpiSsm *init_ssm = fpi_ssm_new (FP_DEVICE (dev), init_ssm_run_state, SSM_INIT_DONE);

  fpi_ssm_start (init_ssm, dev_init_done);
}
*/

static void
dev_init (FpImageDevice *dev)
{
  fp_dbg ("EGIS INIT");
  GError *error = NULL;

  FpiSsm *init_ssm = fpi_ssm_new (FP_DEVICE (dev), init_ssm_run_state, SSM_INIT_DONE);

  fpi_ssm_start (init_ssm, dev_init_done);
}


static void
dev_deinit (FpImageDevice *dev)
{
  fp_dbg ("EGIS DEINIT");
  GError *error = NULL;
  FpDeviceEgis057E *self = FPI_DEVICE_EGIS057E (dev);

  if (self->running)
    {
      self->stop = TRUE;
    }
  else
    {
      g_usb_device_release_interface (fpi_device_get_usb_device (FP_DEVICE (dev)), 0, 0, &error);

      fpi_image_device_close_complete (dev, error);
    }
}

static void
dev_stop (FpImageDevice *dev)
{
  fp_dbg ("EGIS STOP");
  FpDeviceEgis057E *self = FPI_DEVICE_EGIS057E (dev);

  if (self->running)
    self->stop = TRUE;
  else
    fpi_image_device_deactivate_complete (dev, NULL);
}

static void
dev_start (FpImageDevice *dev)
{
  fp_dbg ("EGIS START");
  FpDeviceEgis057E *self = FPI_DEVICE_EGIS057E (dev);

  FpiSsm *ssm = fpi_ssm_new_full (FP_DEVICE (dev), img_ssm_run_state, IMG_SSM_DONE, IMG_SSM_FREE_DATA, "image capture");

  self->stop = FALSE;

  self->running = TRUE;

  fpi_ssm_start (ssm, loop_complete);

  fp_dbg ("EGIS START DONE");
  fpi_image_device_activate_complete (dev, NULL);

}

static const FpIdEntry id_table[] = {
  { .vid = 0x1c7a, .pid = 0x057e, },
  { .vid = 0,      .pid = 0, },
};

static void
fpi_device_egis057e_init (FpDeviceEgis057E *self)
{
}

/*static void
fpi_device_egis057e_finalize (GObject *this)
{
  FpDeviceEgis057E *self = FPI_DEVICE_EGIS057E (this);

  g_clear_pointer (&self->calibration_sequence, g_free);
}*/

static void
fpi_device_egis057e_class_init (FpDeviceEgis057EClass *klass)
{
  FpDeviceClass *dev_class = FP_DEVICE_CLASS (klass);
  FpImageDeviceClass *img_class = FP_IMAGE_DEVICE_CLASS (klass);

  dev_class->id = "egis057e";
  dev_class->full_name = "LighTuning Technology Inc. EgisTec EH57E";
  dev_class->type = FP_DEVICE_TYPE_USB;
  dev_class->id_table = id_table;
  dev_class->scan_type = FP_SCAN_TYPE_SWIPE;

  img_class->img_open = dev_init;
  img_class->img_close = dev_deinit;
  img_class->activate = dev_start;
  img_class->deactivate = dev_stop;

  img_class->img_width = EGIS057E_IMGWIDTH;
  img_class->img_height = -1;

  img_class->bz3_threshold = EGIS057E_BZ3_THRESHOLD;

  //G_OBJECT_CLASS (klass)->finalize = fpi_device_egis057e_finalize;
}
