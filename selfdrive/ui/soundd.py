import math
import numpy as np
import time
import wave


from cereal import car, messaging
from openpilot.common.basedir import BASEDIR
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import Ratekeeper
from openpilot.common.retry import retry
from openpilot.common.swaglog import cloudlog

from openpilot.system import micd
from openpilot.common.params import Params

SAMPLE_RATE = 48000
SAMPLE_BUFFER = 4096 # (approx 100ms)
MAX_VOLUME = 1.0
MIN_VOLUME = 0.1
SELFDRIVE_STATE_TIMEOUT = 5 # 5 seconds
FILTER_DT = 1. / (micd.SAMPLE_RATE / micd.FFT_SAMPLES)

AMBIENT_DB = 30 # DB where MIN_VOLUME is applied
DB_SCALE = 30 # AMBIENT_DB + DB_SCALE is where MAX_VOLUME is applied

AudibleAlert = car.CarControl.HUDControl.AudibleAlert


sound_list: dict[int, tuple[str, int | None, float]] = {
  # AudibleAlert, file name, play count (none for infinite)
  AudibleAlert.engage: ("engage.wav", 1, MAX_VOLUME),
  AudibleAlert.disengage: ("disengage.wav", 1, MAX_VOLUME),
  AudibleAlert.refuse: ("refuse.wav", 1, MAX_VOLUME),

  AudibleAlert.prompt: ("prompt.wav", 1, MAX_VOLUME),
  AudibleAlert.promptRepeat: ("prompt.wav", None, MAX_VOLUME),
  AudibleAlert.promptDistracted: ("prompt_distracted.wav", None, MAX_VOLUME),

  AudibleAlert.warningSoft: ("warning_soft.wav", None, MAX_VOLUME),
  AudibleAlert.warningImmediate: ("warning_immediate.wav", None, MAX_VOLUME),

  AudibleAlert.engageBrakehold: ("engage_brakehold.wav", 1, MAX_VOLUME),
}

# Extra one-shot sounds that are not alerts: they are requested by a flag in radarState and play once on its rising edge,
# on top of whatever alert sound is playing. (flag in radarState, switch in the settings, file name)
extra_sound_list: list[tuple[str, str, str]] = [
  ("leadDepart", "LeadDepartAlert", "lead_depart.wav"),   # the stopped car in front has driven off
  ("cutInSound", "CutInSound", "cut_in.wav"),             # a car from the next lane is cutting in
]
EXTRA_MIN_VOLUME = 0.3   # the extra sounds are soft, do not let them drop to the quietest alert volume


def check_selfdrive_timeout_alert(sm):
  ss_missing = time.monotonic() - sm.recv_time['selfdriveState']

  if ss_missing > SELFDRIVE_STATE_TIMEOUT:
    if sm['selfdriveState'].enabled and (ss_missing - SELFDRIVE_STATE_TIMEOUT) < 10:
      return True

  return False


class Soundd:
  def __init__(self):
    self.load_sounds()
    self.params = Params()

    self.current_alert = AudibleAlert.none
    self.current_volume = MIN_VOLUME
    self.current_sound_frame = 0

    self.selfdrive_timeout_alert = False

    self.spl_filter_weighted = FirstOrderFilter(0, 2.5, FILTER_DT, initialized=False)

    try:
      self.quiet_drive = self.params.get_bool("QuietDrive")
    except Exception:
      self.quiet_drive = 0

    # extra one-shot sounds
    self.extra_playing: list[list] = []                       # [samples, next frame] of each sound being played
    self.extra_flag_prev = {flag: False for flag, _, _ in extra_sound_list}
    self.extra_enabled = {flag: False for flag, _, _ in extra_sound_list}
    self.extra_params_t = 0.0

  def load_sounds(self):
    self.loaded_sounds: dict[int, np.ndarray] = {}

    # Load all sounds
    for sound in sound_list:
      filename, play_count, volume = sound_list[sound]

      with wave.open(BASEDIR + "/selfdrive/assets/sounds/" + filename, 'r') as wavefile:
        assert wavefile.getnchannels() == 1
        assert wavefile.getsampwidth() == 2
        assert wavefile.getframerate() == SAMPLE_RATE

        length = wavefile.getnframes()
        self.loaded_sounds[sound] = np.frombuffer(wavefile.readframes(length), dtype=np.int16).astype(np.float32) / (2**16/2)

    # extra one-shot sounds: a missing or unusable file only disables that one sound
    self.extra_sounds: dict[str, np.ndarray] = {}
    for flag, _, filename in extra_sound_list:
      try:
        with wave.open(BASEDIR + "/selfdrive/assets/sounds/" + filename, 'r') as wavefile:
          if wavefile.getnchannels() == 1 and wavefile.getsampwidth() == 2 and wavefile.getframerate() == SAMPLE_RATE:
            data = wavefile.readframes(wavefile.getnframes())
            self.extra_sounds[flag] = np.frombuffer(data, dtype=np.int16).astype(np.float32) / (2**16/2)
      except Exception:
        cloudlog.exception(f"soundd: could not load {filename}")

  def get_sound_data(self, frames): # get "frames" worth of data from the current alert sound, looping when required

    ret = np.zeros(frames, dtype=np.float32)

    if self.current_alert != AudibleAlert.none:
      num_loops = sound_list[self.current_alert][1]
      sound_data = self.loaded_sounds[self.current_alert]
      written_frames = 0

      current_sound_frame = self.current_sound_frame % len(sound_data)
      loops = self.current_sound_frame // len(sound_data)

      while written_frames < frames and (num_loops is None or loops < num_loops):
        available_frames = sound_data.shape[0] - current_sound_frame
        frames_to_write = min(available_frames, frames - written_frames)
        ret[written_frames:written_frames+frames_to_write] = sound_data[current_sound_frame:current_sound_frame+frames_to_write]
        written_frames += frames_to_write
        self.current_sound_frame += frames_to_write

      if self.quiet_drive and self.current_alert in [AudibleAlert.engage, AudibleAlert.disengage]:
        self.current_volume = 0
    ret = ret * self.current_volume

    # mix in the extra one-shot sounds
    if self.extra_playing:
      volume = max(self.current_volume, EXTRA_MIN_VOLUME)
      for item in list(self.extra_playing):
        data, pos = item
        n = min(frames, len(data) - pos)
        if n > 0:
          ret[:n] += data[pos:pos + n] * volume
          item[1] = pos + n
        if item[1] >= len(data):
          self.extra_playing.remove(item)
      np.clip(ret, -1.0, 1.0, out=ret)
    return ret

  def update_extra_sounds(self, sm):
    # the switches can be changed while driving: check them every two seconds
    now = time.monotonic()
    if now - self.extra_params_t > 2.0:
      self.extra_params_t = now
      for flag, param, _ in extra_sound_list:
        try:
          self.extra_enabled[flag] = self.params.get_bool(param)
        except Exception:
          self.extra_enabled[flag] = False

    if not sm.updated['radarState']:
      return
    for flag, _, _ in extra_sound_list:
      value = bool(getattr(sm['radarState'], flag)) and sm.valid['radarState']
      if value and not self.extra_flag_prev[flag] and self.extra_enabled[flag] and flag in self.extra_sounds:
        if len(self.extra_playing) < 4:
          self.extra_playing.append([self.extra_sounds[flag], 0])
      self.extra_flag_prev[flag] = value

  def callback(self, data_out: np.ndarray, frames: int, time, status) -> None:
    if status:
      cloudlog.warning(f"soundd stream over/underflow: {status}")
    data_out[:frames, 0] = self.get_sound_data(frames)

  def update_alert(self, new_alert):
    current_alert_played_once = self.current_alert == AudibleAlert.none or self.current_sound_frame > len(self.loaded_sounds[self.current_alert])
    if self.current_alert != new_alert and (new_alert != AudibleAlert.none or current_alert_played_once):
      self.current_alert = new_alert
      self.current_sound_frame = 0

  def get_audible_alert(self, sm):
    if sm.updated['selfdriveState']:
      new_alert = sm['selfdriveState'].alertSound.raw
      self.update_alert(new_alert)
    elif check_selfdrive_timeout_alert(sm):
      self.update_alert(AudibleAlert.warningImmediate)
      self.selfdrive_timeout_alert = True
    elif self.selfdrive_timeout_alert:
      self.update_alert(AudibleAlert.none)
      self.selfdrive_timeout_alert = False

  def calculate_volume(self, weighted_db):
    volume = ((weighted_db - AMBIENT_DB) / DB_SCALE) * (MAX_VOLUME - MIN_VOLUME) + MIN_VOLUME
    return math.pow(10, (np.clip(volume, MIN_VOLUME, MAX_VOLUME) - 1))

  @retry(attempts=7, delay=3)
  def get_stream(self, sd):
    # reload sounddevice to reinitialize portaudio
    sd._terminate()
    sd._initialize()
    return sd.OutputStream(channels=1, samplerate=SAMPLE_RATE, callback=self.callback, blocksize=SAMPLE_BUFFER)

  def soundd_thread(self):
    # sounddevice must be imported after forking processes
    import sounddevice as sd

    sm = messaging.SubMaster(['selfdriveState', 'soundPressure', 'radarState'])

    with self.get_stream(sd) as stream:
      rk = Ratekeeper(20)

      cloudlog.info(f"soundd stream started: {stream.samplerate=} {stream.channels=} {stream.dtype=} {stream.device=}, {stream.blocksize=}")
      while True:
        sm.update(0)

        if sm.updated['soundPressure'] and self.current_alert == AudibleAlert.none: # only update volume filter when not playing alert
          self.spl_filter_weighted.update(sm["soundPressure"].soundPressureWeightedDb)
          self.current_volume = self.calculate_volume(float(self.spl_filter_weighted.x))

        self.get_audible_alert(sm)
        self.update_extra_sounds(sm)

        rk.keep_time()

        assert stream.active


def main():
  s = Soundd()
  s.soundd_thread()


if __name__ == "__main__":
  main()
