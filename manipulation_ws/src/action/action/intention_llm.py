import cv2
import argparse
import threading
from matplotlib import text
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from action_interfaces.msg import FileStatus
from action_interfaces.msg import Labels
from std_msgs.msg import String
import os
import sys
import json
import shutil
from datetime import datetime
from pathlib import Path
from intention_utils.intention import Intention
HIGH_LEVEL_PATH = os.path.abspath(os.path.join(__file__, "../../../../../high_level/src"))
if HIGH_LEVEL_PATH not in sys.path:
    sys.path.append(HIGH_LEVEL_PATH)
from transcribe.tts import play_text_to_speech
import test_mode
from transcribe.stt import VoiceTranscriber

from mistral_ai.mistral import Mistralmodel
from mistral_ai.llm import run_mistral_llm_direct
from mistral_ai.prompts.intention_prompt import intention_system_prompt_combined
from intention_utils.combined_score import combine_label_scores, fill_and_sort_label_info, COMBINED_LABELS

# def ask_label_tts(labels, transcriber):
#     labels = list(set(labels))
#     label_str = ", ".join(labels)
#     if len(labels) == 0:
#         last_query_result =""
#     elif len(labels) == 1:
#         tts_text = f"Are you looking for {label_str}?"
#         play_text_to_speech(tts_text, language='en')
#         stt_text = transcriber.auto_record_and_transcribe(5)
#         print(f"📝 STT Result: {stt_text}")


#         if stt_text and ("yes" in stt_text.lower() or
#                         labels[0].lower() in stt_text.lower()):
#             play_text_to_speech(
#                 "OK！",
#                 language='en'
#             )
#             last_query_result = f'please give me "{labels[0]}"'
#         else:
#             last_query_result =""

#     else:
#         tts_text = f"There are {label_str}. What do you want?"
#         play_text_to_speech(tts_text, language='en')
#         stt_text = transcriber.auto_record_and_transcribe(5)
#         print(f"📝 STT Result: {stt_text}")

        # found = ""
        # if stt_text:
        #     stt_lower = stt_text.lower()
        #     for item in labels:
        #         if item.lower() in stt_lower:
        #             found = item
        #             break
        # if found:
        #     last_query_result = f'please give me "{found}"'
            
        #     play_text_to_speech(
        #         "OK！",
        #         language='en'
        #     )
        # else:
        #     last_query_result = ""
        
    #     last_query_result = stt_text if stt_text else ""
        
    #     play_text_to_speech(
    #         "OK！",
    #         language='en'
    #     )
    
    # print(last_query_result)
    # return last_query_result

class IntentionLLM(Node):
    def __init__(self, participant_code="unknown", combined_score=False):
        super().__init__('intention_llm')
        self.participant_code = participant_code
        self.combined_score = combined_score

        # self.transcriber = VoiceTranscriber()
        self.client = Mistralmodel()
        self.intention = Intention()
        
        CUR_DIR = os.path.dirname(os.path.abspath(__file__))
       
        self.rs_rgb_path = os.path.abspath(
            os.path.join(CUR_DIR, '../../../../manipulation_ws/saved_images/rs_rgb.png')
        )
        
        self.scenario_img_path = os.path.abspath(
            os.path.join(CUR_DIR, '../../../../manipulation_ws/saved_images/r_scenario.png')
        )
        
        self.saved_intention_data_path = os.path.abspath(
            os.path.join(CUR_DIR, f'../../../../manipulation_ws/saved_intention_data/{self.participant_code}_folder')
        )
        os.makedirs(self.saved_intention_data_path, exist_ok=True)
        
        
        self.copy_rgbd_path = os.path.abspath(
            os.path.join(CUR_DIR, '../../../../manipulation_ws/saved_images')
        )
        
        self.file_path = os.path.abspath(
            os.path.join(CUR_DIR, '../../../../high_level/src/transcribe/transcription.txt')
        )

        self._copy_rgbd_files_to_participant_folder()

        self._cb_group = ReentrantCallbackGroup()
        self._gaze_event = threading.Event()

        self.file_status_sub = self.create_subscription(
            FileStatus,
            'file_status',
            self.file_status_cb,
            10,
            callback_group=self._cb_group
        )
        self.speech_changed = False
        self.new_file_content = None

        self.label_sub = self.create_subscription(
            Labels,
            'label_output',
            self.label_cb,
            10,
            callback_group=self._cb_group
        )

        # Publish plain string input/output for intention LLM pipeline.
        self.intention_llm_input_publishers = self.create_publisher(
            String,
            'intention_llm_input',
            10
        )
        self.intention_llm_output_publishers = self.create_publisher(
            String,
            'intention_llm_output',
            10
        )
        
        self.latest_gesture_info = None
        self.latest_gaze_info = None
        self.all_labels = None

        self.gesture_history = []  # Store the latest gesture_info JSON strings
        self.gaze_history = []     # Store the latest gaze_info JSON strings
        self.max_history_size = 10 # TODO: tune this size based on gaze label frequency

        self.llm_call_index = {}  # per name prefix ("" or "test_")

        self.get_logger().info('Intention LLM Node has been started.')
        self.get_logger().info(f'participant_code: {self.participant_code}')
        self.get_logger().info(f'combined_score: {self.combined_score}')

    def _save_images_before_llm(self):
        prefix = test_mode.prefix()
        self.llm_call_index[prefix] = self.llm_call_index.get(prefix, 0) + 1
        idx = self.llm_call_index[prefix]
        sensor_data_dir = os.path.join(self.saved_intention_data_path, "sensor_data")
        os.makedirs(sensor_data_dir, exist_ok=True)
        for src_filename, dst_filename in [
            ("rs_rgb.png", f"{prefix}{idx:03d}_rs_rgb.png"),
            ("r_scenario.png", f"{prefix}{idx:03d}_r_scenario.png"),
        ]:
            src_path = os.path.join(self.copy_rgbd_path, src_filename)
            dst_path = os.path.join(sensor_data_dir, dst_filename)
            if not os.path.isfile(src_path):
                self.get_logger().warn(f"Source file not found, skip: {src_path}")
                continue
            try:
                shutil.copy2(src_path, dst_path)
                self.get_logger().info(f"Saved pre-LLM image [{idx}]: {dst_path}")
            except OSError as e:
                self.get_logger().error(f"Failed to save {src_path} -> {dst_path}: {e}")

    def _copy_rgbd_files_to_participant_folder(self):
        files_to_copy = ["l_depth.npy", "l_rgb.png", "rs_depth.npy", "rs_rgb.png"]
        sensor_data_dir = os.path.join(self.saved_intention_data_path, "sensor_data")
        os.makedirs(sensor_data_dir, exist_ok=True)

        for filename in files_to_copy:
            src_path = os.path.join(self.copy_rgbd_path, filename)
            dst_path = os.path.join(sensor_data_dir, filename)

            if not os.path.isfile(src_path):
                self.get_logger().warn(f"Source file not found, skip copy: {src_path}")
                continue

            try:
                shutil.copy2(src_path, dst_path)
                self.get_logger().info(f"Copied {filename} to participant folder: {dst_path}")
            except OSError as e:
                self.get_logger().error(f"Failed to copy {src_path} -> {dst_path}: {e}")

    def _save_json(self, input_text, cmd_str, gesture_str, gaze_str, scenario_labels_str, response, audio_response, content, json_blocks, combined_str=None):
        ts = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        input_payload = {
            "timestamp": datetime.now().isoformat(timespec="milliseconds"),
            "speech_command": cmd_str,
            "gesture_label": gesture_str,
            "gaze_label": gaze_str,
            "scenario_labels": scenario_labels_str,
            "input": input_text,
        }
        if combined_str is not None:
            input_payload["combined_label_score"] = combined_str
        payload = {
            "self_id": self.participant_code,
            "intention_llm_input": input_payload,
            "intention_llm_output": {
                "audio_response": audio_response,
                "response_content": response,
                "content": content,
                "json_blocks": json_blocks,
            },
        }
        file_path = os.path.join(self.saved_intention_data_path, f"{test_mode.prefix()}{self.participant_code}_intention_data_{ts}.json")
        with open(file_path, "w", encoding="utf-8") as f:
            json.dump(payload, f, ensure_ascii=False, indent=2)
        self.get_logger().info(f"Saved intention data JSON: {file_path}")

    def label_cb(self, msg):
        # Add to history
        self.gesture_history.append(msg.gesture_info)
        self.gaze_history.append(msg.gaze_info)

        # Keep history size within limit
        if len(self.gesture_history) > self.max_history_size:
            self.gesture_history.pop(0)
        if len(self.gaze_history) > self.max_history_size:
            self.gaze_history.pop(0)

        # Find the latest non-empty labels from history
        self.latest_gesture_info = self._find_latest_non_empty(self.gesture_history)
        self.latest_gaze_info = self._find_latest_non_empty(self.gaze_history)
        
        self.get_logger().info(f"Received gesture info: {msg.gesture_info}, Received gaze info: {msg.gaze_info}")
        self.get_logger().info(f"Latest non-empty gesture info: {self.latest_gesture_info}, Latest non-empty gaze info: {self.latest_gaze_info}")

        if self.latest_gaze_info is not None and self.latest_gaze_info != "None" and self.latest_gaze_info != "[]":
            self._gaze_event.set()
    
    def _find_latest_non_empty(self, history_list):
        """Find the latest non-empty labels from history"""
        # Start searching from the latest
        for info in reversed(history_list):
            if info and info.strip() and info.strip() != "[]" and info.strip() != "None":
                return info
        return None

    def file_status_cb(self, msg):
        call_llm = False
        wait_time = 2  # seconds
        self.speech_changed = msg.changed
        self.new_file_content = msg.content
        if self.speech_changed:
            self.get_logger().info(f"File changed: {self.speech_changed}, Content: {self.new_file_content}")


        if self.speech_changed == True and self.new_file_content is not None and self.new_file_content != "":
            self._gaze_event.clear()
            self.get_logger().info(f"Waiting up to {wait_time}s for gaze info...")
            got_gaze = self._gaze_event.wait(timeout=wait_time)
            if got_gaze:
                self.get_logger().info(f"Got gaze info within {wait_time}s, calling LLM.")
            else:
                self.get_logger().info(f"{wait_time}s timeout: no gaze info, calling LLM anyway.")
            call_llm = True
        
        if call_llm:    
            cmd_str = self.new_file_content if self.new_file_content else "None"
            gesture_str = self.latest_gesture_info if self.latest_gesture_info else "None"
            gaze_str = self.latest_gaze_info if self.latest_gaze_info else "None"
            
            
            rs_rgb = cv2.imread(self.rs_rgb_path)
            # YOLO still runs to save r_scenario.png, but scenario labels are fixed to the full object set
            self.intention.get_scenario_yolo_labels(rs_rgb, self.scenario_img_path)
            scenario_labels_str = ", ".join(COMBINED_LABELS)
            
            combined_str = None
            if self.combined_score:
                combined_str = combine_label_scores(gesture_str, gaze_str)
                input = (
                    f"I have a speech command: {cmd_str}, "
                    f"combined gesture and gaze info: {combined_str}. "
                    f"scenario labels: {scenario_labels_str}."
                )
            else:
                # Pad to all 8 labels (missing -> score 0), alphabetical order
                gesture_llm_str = fill_and_sort_label_info(gesture_str)
                gaze_llm_str = fill_and_sort_label_info(gaze_str)
                input = (
                    f"I have a speech command: {cmd_str}, "
                    f"gesture info: {gesture_llm_str} and "
                    f"gaze info: {gaze_llm_str}. "
                    f"scenario labels: {scenario_labels_str}."
                )
            print(f"📝 Intention Input: {input}")
            input_msg = String()
            input_msg.data = input
            self.intention_llm_input_publishers.publish(input_msg)

            self._save_images_before_llm()
            response, audio_response, content, json_blocks = run_mistral_llm_direct(
                input,
                self.client,
                system_prompt=intention_system_prompt_combined if self.combined_score else None,
            )
            
            output_payload = {
                "response": response,
                "audio_response": audio_response,
                "content": content,
                "json_blocks": json_blocks,
            }
            output_msg = String()
            output_msg.data = json.dumps(output_payload, ensure_ascii=False)
            self.intention_llm_output_publishers.publish(output_msg)
            
            self._save_json(input, cmd_str, gesture_str, gaze_str, scenario_labels_str, response, audio_response, content, json_blocks, combined_str)
            
            # Path("./src/mistral_ai/scripts/llm_script.txt").write_text(audio_response, encoding="utf-8")
            
            if audio_response:
                play_text_to_speech(audio_response, language='en')
                
            if response != "":
                with open(self.file_path, 'w', encoding='utf-8') as f:
                    f.write(response)

            self.latest_gesture_info, self.latest_gaze_info, self.new_file_content = None, None, None
            self.gesture_history.clear()
            self.gaze_history.clear()
            
        else:
            response, content, json_blocks = "", "", ""
            output = None   
            # elif self.latest_gaze_labels is not None and self.latest_gesture_labels is not None :
            #     self.all_labels = list(set(self.latest_gesture_labels + self.latest_gaze_labels))
            #     if len(self.all_labels) > 0:
            #         cmd = ask_label_tts(self.all_labels, self.transcriber)
            #         cmd_str = cmd if cmd else "None"
            #         gesture_str = ", ".join(self.latest_gesture_labels) if self.latest_gesture_labels else "None"
            #         gaze_str = ", ".join(self.latest_gaze_labels) if self.latest_gaze_labels else "None"

            #         output = (
            #             f"I have a speech command: '{cmd_str}', "
            #             f"gesture label: '{gesture_str}' and "
            #             f"gaze label: '{gaze_str}'."
            #         )
            #         response, content, json_blocks = run_mistral_llm_direct(
            #             output,
            #             self.client,
            #         )

            #         if response != "":
            #             with open(self.file_path, 'w', encoding='utf-8') as f:
            #               f.write(response)
            #         self.latest_gesture_labels, self.latest_gaze_labels, cmd_str = None, None, None
            #     else:
            #         response = None
            #         content = None
            #         json_blocks = None
            #         output = None
            
            # print(f"=====: {response}, Content: {content}, json blocks: {json_blocks}")
            # print(f"📝 Intention Output: {output}")
            




def main(args=None):
    argv = args if args is not None else sys.argv[1:]
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument('--participant_code', type=str, default='unknown')
    parser.add_argument('--combined_score', action='store_true',
                        help='Fuse gesture and gaze scores (product + normalize) and send only the fused scores to the LLM.')
    known_args, remaining_args = parser.parse_known_args(argv)

    rclpy.init(args=remaining_args)
    node = IntentionLLM(participant_code=known_args.participant_code,
                        combined_score=known_args.combined_score)
    test_mode.attach(node)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.spin()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
