#include "snapshot_recorder.hpp"
#include "rts/godot_wrapper/godot_utils.hpp"
#include <cstdint>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <sstream>
#include <system_error>

namespace rts
{
    SnapshotRecorder::SnapshotRecorder()
    {
        is_recording = false;
        recording_session_counter = 0;
        frame_index = 0;
        frames_since_last_capture = 0;
        capture_every_n_frames = 6;
    }

    void SnapshotRecorder::toggle_recording(const string &scene_name)
    {
        if (is_recording)
        {
            stop_recording();
        }
        else
        {
            start_recording(scene_name);
        }
    }

    void SnapshotRecorder::start_recording(const string &scene_name)
    {
        recording_session_counter++;
        current_folder_path = create_recording_folder_path(scene_name, recording_session_counter);

        std::error_code error_code;
        std::filesystem::create_directories(current_folder_path, error_code);
        if (error_code)
        {
            is_recording = false;
            GodotUtils::print("SnapshotRecorder: failed to create folder " + current_folder_path);
            return;
        }

        frame_index = 0;
        frames_since_last_capture = capture_every_n_frames;
        is_recording = true;
        GodotUtils::print("SnapshotRecorder: started recording to " + current_folder_path);
    }

    void SnapshotRecorder::stop_recording()
    {
        if (is_recording)
        {
            is_recording = false;
            GodotUtils::print(
                "SnapshotRecorder: stopped recording (" +
                to_string(frame_index) +
                " frames saved in " +
                current_folder_path +
                ")");
        }
    }

    void SnapshotRecorder::clear_recordings()
    {
        if (is_recording)
        {
            stop_recording();
        }

        std::error_code error_code;
        std::uintmax_t removed_count = std::filesystem::remove_all("recordings", error_code);
        if (error_code)
        {
            GodotUtils::print("SnapshotRecorder: failed to clear recordings folder");
            return;
        }

        recording_session_counter = 0;
        frame_index = 0;
        current_folder_path = "";
        GodotUtils::print(
            "SnapshotRecorder: cleared recordings folder (" +
            to_string((unsigned long long)removed_count) +
            " entries removed)");
    }

    void SnapshotRecorder::update(GodotScreenSystem &godot_screen_system, GodotWorld &godot_world)
    {
        if (!is_recording)
        {
            return;
        }

        frames_since_last_capture++;
        if (frames_since_last_capture >= capture_every_n_frames)
        {
            frames_since_last_capture = 0;
            frame_index++;

            ostringstream frame_stream;
            frame_stream << current_folder_path << "/frame_" << std::setw(5) << std::setfill('0') << frame_index << ".png";
            godot_screen_system.save_screenshot(godot_world, frame_stream.str());
        }
    }

    string SnapshotRecorder::create_recording_folder_path(const string &scene_name, int session_counter)
    {
        string sanitized;
        int scene_name_length = scene_name.size();
        for (int i = 0; i < scene_name_length; i++)
        {
            char c = scene_name[i];
            bool is_upper = (c >= 'A' && c <= 'Z');
            bool is_lower = (c >= 'a' && c <= 'z');
            bool is_digit = (c >= '0' && c <= '9');
            if (is_upper)
            {
                sanitized.push_back((char)(c - 'A' + 'a'));
            }
            else if (is_lower || is_digit || c == '_' || c == '-')
            {
                sanitized.push_back(c);
            }
            else
            {
                sanitized.push_back('_');
            }
        }
        if (sanitized.size() == 0)
        {
            sanitized = "scene";
        }

        std::time_t now_time = std::time(nullptr);
        std::tm local_tm;
        localtime_r(&now_time, &local_tm);

        char timestamp_buffer[32];
        std::strftime(timestamp_buffer, sizeof(timestamp_buffer), "%Y%m%d_%H%M%S", &local_tm);

        ostringstream folder_stream;
        folder_stream << "recordings/recording_" << sanitized << "_" << timestamp_buffer << "_"
                      << std::setw(3) << std::setfill('0') << session_counter;
        return folder_stream.str();
    }
}
