import threading
import time
import sys
import os
import argparse
sys.path.append(os.path.join(os.path.dirname(__file__), "src"))
from transcribe.stt import run_stt, NEW_TEXT_EVENT, VoiceTranscriber
from transcribe.tts import run_tts
from mistral_ai.llm import run_mistral_llm
from execute.actions import execute_action_sequence
from mistral_ai.vlm import run_mistral_vlm
from src.mistral_ai.mistral import Mistralmodel
from src.execute.element_action import *
from src.subscribe.switch_subscriber import start_switch_subscriber, reset_requested
from src import test_mode

SPEECH_FILE = "src/transcribe/speech.txt"
TRANS_FILE = "src/transcribe/transcription.txt"
VLM_FILE = "src/mistral_ai/scripts/vlm_script.txt"
VLM_JSON_FILE = "src/mistral_ai/scripts/vlm_script.json"
LLM_FILE = "src/mistral_ai/scripts/llm_script.txt"
LLM_JSON_FILE = "src/mistral_ai/scripts/llm_script.json"
import json

transcriber=VoiceTranscriber()

def stt_thread():
    # run in background
    run_stt(transcriber=transcriber)

# def intention_dection_thread():
#     intention_predict("yolov8x-oiv7.pt")




if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--participant", default="unknown", help="Participant ID, e.g. P001")
    parser.add_argument("--no_grasp_cache", action="store_true",
                        help="Do not use the grasp cache process (original online pipeline)")
    args, _ = parser.parse_known_args()

    executor = ActionExecutor(participant=args.participant)

    # clear transcription.txt
    with open(SPEECH_FILE, "w", encoding="utf-8") as f:
        f.write("")
    with open(TRANS_FILE, "w", encoding="utf-8") as f:
        f.write("")
    with open(VLM_FILE, "w", encoding="utf-8") as f:
        f.write("")
    with open(VLM_JSON_FILE , "w", encoding="utf-8") as f:
        f.write("")
    with open(LLM_FILE, "w", encoding="utf-8") as f:
        f.write("")
    with open(LLM_JSON_FILE, "w", encoding="utf-8") as f:
        f.write("")

    # 1. start stt thread
    threading.Thread(target=stt_thread, daemon=True).start()
    # 2. start intention detection thread
    # threading.Thread(target=intention_detection_thread, daemon=True).start()
    # 3. start test mode subscriber (before the reset switch thread, it runs rclpy.init here)
    test_mode.start_subscriber()
    # 4. start reset switch subscriber
    start_switch_subscriber(topic_name="/reset_switch")
    # 5. connect to the grasp cache process (src/grasp/grasp_cache.py, needs rclpy initialized above)
    grasp_cache = None
    if not args.no_grasp_cache:
        from src.grasp.grasp_cache_client import GraspCacheClient
        grasp_cache = GraspCacheClient()
        grasp_cache.set_active([])  # clear a lock left by a previous run
        executor.grasp_cache = grasp_cache
    else:
        print("ℹ️ Grasp cache disabled (--no_grasp_cache).")
        executor.segmenter  # load SAM etc. at startup, as before

    print("🟢 New task thread started.")
    last_processed_mtime_ns = None
    print("🟢 STT thread started. Waiting for new speech...")

    # 5. start Mistral model
    llm_client = Mistralmodel()
    vlm_client = Mistralmodel()

    while True:
        # reset_switch received while idle or after the last action: reset now
        if reset_requested():
            executor.handle_reset_switch()

        # # 2. wait for new recording to complete
        # NEW_TEXT_EVENT.wait()
        # NEW_TEXT_EVENT.clear()
        # 3. read latest text
        try:
            current_mtime_ns = os.stat(TRANS_FILE).st_mtime_ns
            with open(TRANS_FILE, "r", encoding="utf-8") as f:
                text = f.read().strip()
        except FileNotFoundError:
            continue

        if not text:
            continue
        # 4. ignore if no new transcription write or invalid text
        if (
            last_processed_mtime_ns is not None
            and current_mtime_ns - last_processed_mtime_ns <= 500_000_000_0
        ):
            continue
        if text == "None" or text == "":
            continue

        last_processed_mtime_ns = current_mtime_ns
        if_success = run_mistral_llm(llm_client)
        # run_tts(LLM_FILE)

        if not if_success:
            print("❌ Planning LLM processing failed. Please try again.")
            continue

        # 5. read JSON action list and execute
        try:
            with open(LLM_JSON_FILE, "r", encoding="utf-8") as f:
                llm_data = json.load(f)
                actions = llm_data.get("actions", [])
                if actions:
                    print(f"🦾 Executing {len(actions)} actions...")
                    # The plan's objects are handled by the arm: no background recompute until done
                    if grasp_cache is not None:
                        grasp_cache.set_active([a.get("target") for a in actions])
                    try:
                        execute_action_sequence(actions, vlm_client, executor=executor)
                    finally:
                        if grasp_cache is not None:
                            grasp_cache.set_active([])
                else:
                    print("ℹ️ No actions to execute.")
        except Exception as e:
            print(f"❌ Failed to load or execute actions: {e}")
