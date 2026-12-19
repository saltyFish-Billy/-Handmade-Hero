#ifndef HANDMADE_H
#define HANDMADE_H

#include <math.h>
#include <stdint.h>

#define internal static
#define local_persist static
#define global_variable static

#define Pi32 3.14159265359f

typedef int8_t int8;
typedef int16_t int16;
typedef int32_t int32;
typedef int64_t int64;
typedef int32 bool32;

typedef uint8_t uint8;
typedef uint16_t uint16;
typedef uint32_t uint32;
typedef uint64_t uint64;

typedef float real32;
typedef double real64;

struct v2
{
    real64 X;
    real64 Y;
};

/*
  note:
  HANDMADE_INTERNAL:
  0 - Build for public release
  1 - build for developer only

  HANDMADE_SLOW:
  0 - Not slow code allowed!
  1 - Slow code welcome.
 */

#if HANDMADE_SLOW
#define Assert(Expression) if(!(Expression)) {*(int *)0 = 0;}
#else
#define Assert(Expression)
#endif


#define Kilobytes(Value) ((Value)*1024LL)
#define Megabytes(Value) (Kilobytes(Value)*1024LL)
#define Gigabytes(Value) (Megabytes(Value)*1024LL)
#define Terabytes(Value) (Gigabytes(Value)*1024LL)

// todo: this is Cessy's approach, better use Template instead
#define ArrayCount(Array) (sizeof(Array) / (sizeof(Array)[0]))

/*
  note: Services that the platform layer provides to the game
*/
#if HANDMADE_INTERNAL
struct debug_read_file_result
{
    uint32 ContentsSize;
    void *Contents;
};

typedef debug_read_file_result debug_platform_read_entire_file(const char *Filename);
typedef void debug_platform_free_file_memory(void *Memory);
typedef bool32 debug_platform_write_entire_file(const char *Filename, uint32 MemorySize, void *Memory);
#endif

inline uint32
SafeTruncateUInt64(uint64 Value)
{
    // todo: Defines for maximum values
    
    Assert(Value <= 0xFFFFFFFF);
    uint32 Result = (uint32)Value;    
    return(Result);
}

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
#if HANDMADE_INTERNAL
    bool32 DebugShowGrid;
    bool32 DebugShowHUD;
#endif
};

struct game_sound_output_buffer
{
    int SamplesPerSecond;
    int SampleCount; // Stereo frames, each containing two interleaved int16 samples.
    int16 *Samples;
};

struct game_button_state
{
    int HalfTransitionCount;
    bool32 EndedDown;
};

struct game_controller_input
{
    bool32 IsConnected;
    bool32 IsAnalog;
    real32 StickAverageX;
    real32 StickAverageY;

    union
    {
        game_button_state Buttons[12];
        struct
        {
            game_button_state MoveUp;    // Up arrow / D-pad up
            game_button_state MoveDown;  // Down arrow / D-pad down
            game_button_state MoveLeft;  // Left arrow / D-pad left
            game_button_state MoveRight; // Right arrow / D-pad right

            game_button_state ActionUp;    // W Key / Y Button
            game_button_state ActionDown;  // S Key / A Button 
            game_button_state ActionLeft;  // A Key / X Button
            game_button_state ActionRight; // D Key / B Button
            
            game_button_state LeftShoulder;  // Q key / LeftShoulder
            game_button_state RightShoulder; // E key / RightShouder

            game_button_state Back;
            game_button_state Start;

            // note: add buttons above this terminator
            game_button_state Terminator;
        };
    };
};

struct game_input
{
    game_controller_input Controllers[5]; // note: keyboard + 4 gamepad
    real32 WheelSteps; // accumulated until the next simulation tick
    uint32 WarpKeys; // held number keys 1..3, occupying the old alignment gap
    v2 MouseDrag; // cursor displacement in view heights, +X right and +Y down
};
static_assert(sizeof(game_input) == 624, "Keep the V3 input stride");

inline game_controller_input *GetController(game_input *Input, int ControllerIndex)
{
    Assert(ControllerIndex < ArrayCount(Input->Controllers));
    
    game_controller_input *Result = &Input->Controllers[ControllerIndex];
    return(Result);
}

#if HANDMADE_INTERNAL
// UI commands are consumed once per update, outside recorded flight input.
struct debug_maneuver_input
{
    bool Toggle;
    int MoveSeconds;
    int ChangeMS;
    int Width, Height; // nonzero on a right click, in backbuffer pixels
    v2 Click;
};
#endif

struct game_memory
{
    bool32 IsInitialized;
#if HANDMADE_INTERNAL
    // Uses the old x64 alignment gap. Only a matching host supplies ManeuverInput.
    uint32 PlatformMemorySize = sizeof(game_memory);
#endif
    uint64 PermanentStorageSize;
    void *PermanentStorage; // note: REQUIRED to be cleared to zero at startup, windows does this automatically
    uint64 TransientStorageSize;
    void *TransientStorage;
#if HANDMADE_INTERNAL
    debug_platform_read_entire_file *DEBUGPlatformReadEntireFile;
    debug_platform_free_file_memory *DEBUGPlatformFreeFileMemory;
    debug_platform_write_entire_file *DEBUGPlatformWriteEntireFile;
    debug_maneuver_input ManeuverInput;
#endif
};

#define GAME_INITIALIZE(name) void name(game_memory *Memory)
typedef GAME_INITIALIZE(game_initialize);

#define GAME_UPDATE(name) void name(game_memory *Memory, game_input *Input, real32 DeltaTime)
typedef GAME_UPDATE(game_update);

#define GAME_RENDER(name) void name(const game_memory *Memory, game_offscreen_buffer *Buffer)
typedef GAME_RENDER(game_render);

#define GAME_GET_SOUND_SAMPLES(name) void name(game_memory *Memory, game_sound_output_buffer *SoundBuffer)
typedef GAME_GET_SOUND_SAMPLES(game_get_sound_samples);

struct spacecraft
{
    v2 Position; // km
    v2 Velocity; // km/s
    real64 Rotation; // radians counterclockwise from world +Y
    real64 AngularVelocity; // radians/s
};

enum camera_mode
{
    CameraEarth,
    CameraShip,
    CameraFree,
};

struct camera_state
{
    v2 WorldCenter;
    real64 ViewHeightKm;
    camera_mode Mode;
};

struct flight_trail
{
    v2 Points[1024]; // world positions in km, oldest samples overwritten first
    int Next;
    int Count;
};

struct game_state
{
    // Step 8.2 stored a zero tone and two reserved words here. Zero usage
    // means a full tank, preserving the 16-byte prefix and ship offset.
    real64 FuelUsedKg;
    int ToneHz;
    real32 AudioPhase;
    spacecraft Ship;
    camera_state Camera;
    flight_trail Trail;
};

#endif
