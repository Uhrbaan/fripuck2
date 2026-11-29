# `speakers` — MML melody player

Two layers:

| Layer | File | Role |
|---|---|---|
| Tone generator | `speaker.c/h` | DAC (PA5) + TIM6 + circular DMA, one waveform period, frequency = timer period |
| Melody player | `mml_player.c/h` | Parses an MML string and plays it note by note on the generator |

## Player

- `mml_player_init()` initialises the speaker and creates the player task. It is called
  once at boot (it is not part of the module mask: it needs no sample stream).
- `mml_play("T120 O5 L8 do re mi", MML_FORCE_REPLACE)` copies the score into a small
  static pool and wakes the task; it never blocks the caller.
- A play mode decides what happens if a melody is already playing
  (`MML_PLAY_IF_FREE`, `MML_FORCE_REPLACE`, `MML_QUEUE_NEXT`).
- `mml_stop()` aborts the current melody and clears the queue.
- The full MML syntax table is in `mml_player.h`.

## Integration

The radio chip forwards `SOUND_OPCODE` instructions from the user (`robot.play()` in
Python, `robot.play()` in Lua); `instructions.c` turns them into `mml_play()` calls.

## Gotchas

- The amplifier is powered only while a tone plays (`AUDIO_PWR`, active low).
- `speaker_mute()` is blocking for a few milliseconds: it waits for the DMA to reach a
  zero crossing so that cutting the tone does not click.
- The MML string pool is fixed size (4 slots of 253 bytes): queue more than that and
  older requests are overwritten.
