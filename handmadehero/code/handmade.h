#ifndef HANDMADE_H
#define HANDMADE_H

#include <math.h>
#include <stdint.h>
#include <stddef.h>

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

// The Win32 client stretches this fixed viewport to the window.
constexpr int GameViewWidth = 1920;
constexpr int GameViewHeight = 1080;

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
    int CockpitPage; // 0 map, 1 flight HUD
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
            game_button_state MoveUp;    // Map fast-forward / D-pad up
            game_button_state MoveDown;  // Z reset / D-pad down
            game_button_state MoveLeft;  // Map left, cockpit pitch down
            game_button_state MoveRight; // Map right, cockpit pitch up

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

constexpr uint8 ToggleHohmann = 2;
constexpr uint8 CycleTarget = 1, AddToPlan = 2, ClearPlan = 3, SetItinerary = 4;
constexpr uint8 CycleMapFrame = 1, AutoFrame = 2, ShowLocalSystem = 3, CycleCockpitFrame = 4;
struct route_request
{
    uint8 Stops[16]; // Target codes in order. Zero terminates a short list.
};
static_assert(sizeof(route_request) == sizeof(v2));
struct maneuver_input
{
    uint8 Toggle; // 1 = M, 2 = U. Keep the one-byte replay field.
    bool Execute;
    bool LegacyDeltaV; // V4 recordings opened M with a fixed +100 m/s.
    uint8 PlaybackVersion; // Zero during live play. Recorded clicks depend on the original map.
    int MoveSeconds;
    int ChangeMS;
    int Width, Height; // nonzero on a right click, in backbuffer pixels
    uint8 TargetAction;
    uint8 ToggleFrame; // Y uses the view that was active when the key was pressed.
    int16 AltitudeStepKm;
    union
    {
        v2 Click;
        route_request Itinerary; // SetItinerary and a map click are mutually exclusive.
    };
};

struct game_input
{
    game_controller_input Controllers[5]; // note: keyboard + 4 gamepad
    real32 WheelSteps; // accumulated until the next simulation tick
    uint8 WarpKeys; // number keys 1..3, low byte of the old warp mask
    uint8 RollLeft, RollRight, CircularReset;
    v2 MouseDrag; // cursor displacement in view heights, +X right and +Y down
    maneuver_input Maneuver; // V4: one-shot commands, including automatic execution
};
static_assert(offsetof(game_input, Maneuver) == 624, "Keep the V3 input prefix");

inline game_controller_input *GetController(game_input *Input, int ControllerIndex)
{
    Assert(ControllerIndex < ArrayCount(Input->Controllers));
    
    game_controller_input *Result = &Input->Controllers[ControllerIndex];
    return(Result);
}

struct game_memory
{
    bool32 IsInitialized;
#if HANDMADE_INTERNAL
    // Detect a pre-V4 EXE hot-loading a DLL with the longer game_input.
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
#endif
};

#define GAME_INITIALIZE(name) void name(game_memory *Memory)
typedef GAME_INITIALIZE(game_initialize);

// Optional host hook. Disable and join before unloading the game DLL.
typedef void game_set_background_planning(bool32 Enabled);

// UI events are consumed in message order, before flight shortcuts. Only
// confirmed routes cross into the fixed tick and the recorded input stream.
enum class hud_event { Character, Enter, Back, Escape, Up, Down, Click, Close, Focus, Other };
typedef bool game_hud_input(const game_memory *,game_input *,hud_event,int,int);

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
    CameraBody, // Keep value 0 for existing recordings.
    CameraShip,
    CameraFree,
};

struct camera_state
{
    v2 WorldCenter;
    real64 ViewHeightKm;
    camera_mode Mode;
    uint32 BodyIndex; // V6 uses the former padding. Never store a pointer into the DLL.
};
static_assert(sizeof(camera_state) == 32, "Preserve camera layout in replay snapshots");

struct flight_trail
{
    v2 Points[1024]; // km in active frame, cleared on frame changes
    int Next;
    int Count;
};

struct orbit_info
{
    real64 CircularSpeed, EscapeSpeed;
    real64 Eccentricity;
    v2 PeriapsisDirection;
    real64 PeriapsisKm, ApoapsisKm, PeriodSeconds;
    bool Bound;
};

struct maneuver_preview
{
    bool Valid, Feasible, Impact;
    spacecraft After;
    v2 Direction;
    orbit_info Orbit;
    real64 FuelKg, BurnSeconds;
};

enum class pilot_mode : uint32
{
    Manual, Turning, Waiting, Burning, Complete, Cancelled, TooLate, Blocked
};

enum class delta_v_mode : uint8
{
    Manual, TargetRadius, Circularize, Unavailable, Transfer, Capture, Correction, Arrival
};

struct maneuver_node
{
    real64 Seconds; // signed simulation time to the planned midpoint
    real64 DeltaVMS;
    bool Held;
    uint8 ReferenceIndex;
    uint16 TargetAltitudeKm;
    real32 CorrectionErrorKm;
    maneuver_preview Original;
    real64 FiredSeconds;
    pilot_mode Pilot;
    real64 PeErrorKm, ApErrorKm;
    bool HasApError;
    delta_v_mode DeltaVMode;
    bool Cruising;
    bool CheckedMidcourse;
    real32 ArrivalSeconds;

    bool IsTransfer() const { return DeltaVMode == delta_v_mode::Transfer || DeltaVMode == delta_v_mode::Correction; }
    bool IsHohmann() const { return DeltaVMode == delta_v_mode::TargetRadius || DeltaVMode == delta_v_mode::Arrival; }
    bool Visible() const { return Seconds > 0 || Held; }
    bool Automatic() const
    {
        return Pilot == pilot_mode::Turning || Pilot == pilot_mode::Waiting || Pilot == pilot_mode::Burning;
    }
};


struct confirmed_leg
{
    uint8 Origin, Target; // Flight index and target code, as in game_state.
    uint16 Setting;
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
    // V4: recording can start halfway through a maneuver.
    maneuver_node Node;
    bool WaitForWarpRelease;
    bool LegacyStaticMap; // Uses V6 padding. Older recordings had a stationary Moon.
    uint8 Target; // zero selects local maneuvers
    bool Crashed;
    uint8 DisplayFrame; // zero follows gravity, otherwise index + 1
    uint8 DepartureIndex;
    // Local altitude in km, or heliocentric radius in 0.0001 AU when the Sun is selected.
    uint16 ArrivalSetting;
    real64 SimulationSeconds;
    uint8 LegCount;
    confirmed_leg Legs[16];
    // Roll rotates around the nose without changing planar thrust.
    real64 Roll;
    real64 ThrustN; // signed thrust actually applied on the last tick
};
static_assert(offsetof(game_state, Roll) == 16800, "Preserve the V8 snapshot prefix");
static_assert(offsetof(game_state, Node) == 16488, "Keep the V3 state prefix");
static_assert(sizeof(game_input) == 664 && offsetof(game_state, SimulationSeconds) == 16720,
              "Keep the V4-V6 replay prefix");

#endif
