#ifndef HANDMADE_H
#define HANDMADE_H

/*
  todo: Services that the platform layer provides to the game
*/

/*
  note: services that the game provides to the platform layer
*/

// Four things - timing, controller/keyboard input, bitmap buffer to use, sound buffer



struct game_offscreen_buffer
{
    // note: Pixels are always 32-bits wide, Memory Order BB GG RR XX
    void *Memory;
    int Width;
    int Height;
    int Pitch;
};

struct game_sound_output_buffer
{
    int SamplesPerSecond;
    int SampleCount;
    int16 *Samples;
};

internal void
GameUpdateAndRender(game_offscreen_buffer *Buffer, int BlueOffset, int GreenOffset,
                    game_sound_output_buffer *SoundBuffer, int ToneHz);
#endif
