# llm大模型 主线程 运行
from multiprocessing import Process, Queue
import voice2text_class,chat_model_class,text2voice_class
import time
import aibox_tty
import sys
import argparse
import os

ros_control_enable=True # 现在还不需要线程锁，未来注意线程安全
if ros_control_enable:
    import ros_control
    import rclpy

# Run as script

def parse_command_process(api_key, base_url, yaml_file, model, command_queue, tts_queue, ros_control_queue):
    """在独立进程中运行的命令解析函数"""
    # 在子进程中创建LLM实例
    chat_parser = chat_model_class.LLMCommandParser(api_key=api_key,base_url=base_url,yaml_file=yaml_file,tts_queue=tts_queue, ros_control_queue=ros_control_queue,model=model)
    
    try:
        while True:
            try:
                # 从队列获取需要解析的文本
                text = command_queue.get()
                # 如果收到None，说明要退出进程
                if text is None:
                    break
                print(f"子进程解析命令: {text}")
                chat_parser.parse_command(text, enable_tts=True)
                time.sleep(0.01)
            except KeyboardInterrupt:
                break  # 捕获中断，跳出循环后清理
    except Exception as e:
        print(f"解析进程出错: {e}")

def ttyUSB_process(port,baudrate,data_stamp_queue,send_queue):
    """串口通信进程"""
    try:
        # 串口初始化
        serial_comm=aibox_tty.CrossPlatformSerial(port=port,baudrate=baudrate)

        # 打开串口
        if serial_comm.open():
            try:
                serial_comm.send_data("llm_mode")
                
                # 循环读取数据
                print("开始监听串口数据，按Ctrl+C退出...")
                data_stamp_queue.put([time.time(),True])
                while True:
                    try:
                        data = serial_comm.read_data()
                        if data:
                            data_stamp_queue.put([time.time(),data])
                        elif data is None:
                            if serial_comm.attempt_times > 0:
                                print("连接设备成功")
                                serial_comm.send_data("llm_mode")
                                serial_comm.attempt_times = 0
                        elif data==False:
                            serial_comm.reconnect()
                            time.sleep(3.0)

                        if send_queue.qsize()>0:
                            data=send_queue.get()
                            if data is None:
                                break
                            serial_comm.send_data(data)
                        time.sleep(0.01)
                    except KeyboardInterrupt:
                        break  # 捕获中断，跳出循环后清理
            finally:
                # 关闭串口
                serial_comm.close()
        else:
            
            print("无法打开串口，程序退出")
    except Exception as e:
        print(f"串口进程出错: {e}")
    finally:
        data_stamp_queue.put([time.time(),False])

def ros_control_process(ros_control_queue,tts_queue):
    if ros_control_enable:
        try:
            rclpy.init(args=None)
            ros_controller = ros_control.ros_control(ros_control_queue=ros_control_queue,tts_queue=tts_queue)
            while rclpy.ok():
                try:
                    ros_controller.loop()
                    time.sleep(0.05)
                except KeyboardInterrupt:
                    break  # 捕获中断，跳出循环                
        except Exception as e:
            print(f"ROS控制进程出错: {e}")
        finally:
            rclpy.shutdown()
    else:
        print("rclpy未加载，此时无法控制机器人")

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='LLM Main Program')
    parser.add_argument('--api_key', type=str, default=os.environ.get("DASHSCOPE_API_KEY", ""))
    parser.add_argument('--base_url', type=str, default="https://dashscope.aliyuncs.com/compatible-mode/v1")
    parser.add_argument('--yaml_file', type=str, default="chat_prompt_c2.yaml")
    parser.add_argument('--aibox_serial_port', type=str, default='/dev/aibox')
    parser.add_argument('--baudrate', type=int, default=115200)
    parser.add_argument('--sound_volume', type=int, default=85)
    parser.add_argument('--llm_model', type=str, default='qwen-plus')
    parser.add_argument('--tts_voice', type=str, default='Serena')
    parser.add_argument('--tts_model', type=str, default='qwen-tts')
    parser.add_argument('--asr_model', type=str, default='paraformer-realtime-v2')
    parser.add_argument('--max_sentence_silence', type=int, default=800)
    parser.add_argument('--json_file', type=str, default="my_vocabulary.json")
    

    args = parser.parse_args()

    # 使用解析的参数
    parser_api_key = args.api_key
    parser_base_url = args.base_url
    parser_yaml_file = args.yaml_file
    if ros_control_enable == False:
        parser_serial_port=None
    else:
        parser_serial_port=args.aibox_serial_port
    print("aibox_serial_port:",parser_serial_port,"type:",type(parser_serial_port))
    parser_baudrate=args.baudrate
    parser_sound_volume=args.sound_volume
    parser_llm_model = args.llm_model
    parser_tts_voice = args.tts_voice
    parser_tts_model = args.tts_model
    parser_asr_model = args.asr_model
    parser_max_sentence_silence = args.max_sentence_silence
    parser_json_file = args.json_file

    # 通过queue传递接收到的消息，voice2text -> chat       voice2text -> text2voice       chat -> text2voice      chat -> arm_controller
    llm_mic_running=False
    # --- 主程序入口 ---
    asr_result_queue=Queue()
    command_queue=Queue()
    tts_result_queue=Queue()
    ttyUSB_data_stamp_queue=Queue()
    ttyUSB_send_queue=Queue()
    ros_control_queue=Queue()
    
    # --- 启动语音模块串口进程 ---
    ttyUSB_process_handle=Process(target=ttyUSB_process,args=(parser_serial_port,parser_baudrate,ttyUSB_data_stamp_queue,ttyUSB_send_queue))
    ttyUSB_process_handle.start()

    while True:
        try:
            if ttyUSB_data_stamp_queue.qsize() > 0:
                data_stamp=ttyUSB_data_stamp_queue.get()
                if data_stamp[1] == True:
                    break
                elif data_stamp[1] == False:
                    sys.exit()
            time.sleep(1.0)
        except KeyboardInterrupt:
            sys.exit()
            print("退出程序")
    
    # --- 主程序中启动语音转文字ASR 文字转语音TTS ---
    asr=voice2text_class.RealTimeASR(api_key=parser_api_key,json_file=parser_json_file,result_queue=asr_result_queue,model=parser_asr_model,max_sentence_silence=parser_max_sentence_silence)
    asr.start()

    tts_player = text2voice_class.TTSPlayer(api_key=parser_api_key,voice=parser_tts_voice,volume_percent=parser_sound_volume,rate=24000,model=parser_tts_model)

    # --- 启动动作执行进程 ---
    ros_control_process_handle = Process(target=ros_control_process,args=(ros_control_queue,tts_result_queue))
    ros_control_process_handle.start()

    # --- 创建并启动解析命令的进程 ---
    parser_process_handle = Process(target=parse_command_process,args=(parser_api_key,parser_base_url,parser_yaml_file,parser_llm_model,command_queue,tts_result_queue,ros_control_queue))
    parser_process_handle.start()

    # asr_result_queue.put("小车前进0.27米，抓取橙色的圆柱体，然后放置到蓝色的框中")
    # asr_result_queue.put("抓取红色的方块，然后放置到蓝色的框中")
    # asr_result_queue.put("抓取橙色的圆柱体，然后放置到蓝色的框中")
    # asr_result_queue.put("追踪前方狮子")
    # asr_result_queue.put("向左平移10厘米，向后移动15厘米，原地旋转180度")
    # asr_result_queue.put("向前移动45厘米，向左平移30厘米，原地旋转180度，机械臂第一关节向右旋转45度")
    # asr_result_queue.put("自我介绍一下")
    # asr_result_queue.put("抓取有害垃圾标志方块,放置到灰色的框中")
    # asr_result_queue.put("去篮球场里看看谁在打篮球，去水下科研中心跟研究人员见面问好，到动物园看看有什么动物，最后回到出发区")


    try:
        while True:
            if tts_result_queue.qsize()>0:
                tts_result=tts_result_queue.get()
                tts_player.say(tts_result)

            if ttyUSB_data_stamp_queue.qsize()>0:
                data_stamp=ttyUSB_data_stamp_queue.get()
                if data_stamp[1] == 'llm_mic_start':
                    llm_mic_running=True
            
            asr.audio_loop(llm_mic_running) # 运行在主线程中

            # 检查是否有ASR结果
            while not asr_result_queue.empty():
                llm_mic_running=False # 识别到结果后暂停ASR
                ttyUSB_send_queue.put('llm_mic_end')

                text = asr_result_queue.get()
                print("ASR Result:", text)
                # 将文本发送到解析进程
                command_queue.put(text)
                
            # 短暂休眠，减少CPU占用
            time.sleep(0.05)

    except KeyboardInterrupt:
        print("收到退出信号，正在清理资源...")
    finally:
        # 停止ASR
        asr.stop()
        # 停止TTS
        tts_player.close()
        
        # 发送退出信号给解析进程并等待其结束
        command_queue.put(None)
        ttyUSB_send_queue.put(None)

        ttyUSB_process_handle.join(timeout=5)
        parser_process_handle.join(timeout=5)
        
        # 如果进程仍未结束，强制终止
        if ttyUSB_process_handle.is_alive():
            ttyUSB_process_handle.terminate()

        if parser_process_handle.is_alive():
            parser_process_handle.terminate()

