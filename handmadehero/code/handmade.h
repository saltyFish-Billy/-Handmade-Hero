#if !defined(HANDMADE_H)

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

internal void GameUpdateAndRender(game_offscreen_buffer *Buffer, int BlueOffset, int GreenOffset);
#define HANDMADE_H
#endif
