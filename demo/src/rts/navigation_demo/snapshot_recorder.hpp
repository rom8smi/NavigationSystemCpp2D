#ifndef RTS_SNAPSHOT_RECORDER_HPP
#define RTS_SNAPSHOT_RECORDER_HPP

#include <string>
#include "rts/godot_wrapper/godot_screen_system.hpp"
#include "rts/godot_wrapper/godot_world.hpp"

using namespace std;

namespace rts
{
    struct SnapshotRecorder
    {
        bool is_recording;
        int recording_session_counter;
        int frame_index;
        int frames_since_last_capture;
        int capture_every_n_frames;
        string current_folder_path;

        SnapshotRecorder();
        void toggle_recording(const string &scene_name);
        void start_recording(const string &scene_name);
        void stop_recording();
        void clear_recordings();
        void update(GodotScreenSystem &godot_screen_system, GodotWorld &godot_world);
        static string create_recording_folder_path(const string &scene_name, int session_counter);
    };
}

#endif
