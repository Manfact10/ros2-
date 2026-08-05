#!/usr/bin/env python3
# encoding: utf-8

import cv2,base64,os
from openai import OpenAI

api_key = os.environ.get("DASHSCOPE_API_KEY", "")
base_url = "https://dashscope.aliyuncs.com/compatible-mode/v1"

image_path='/home/pi/ros2_ws/src/car_llm_examples/car_llm_examples/resources/pictures/paper.png'

def main():
    image=cv2.imread(image_path)
    client= OpenAI(api_key=api_key, base_url=base_url)

    ret, buf = cv2.imencode('.jpg', image)
    if not ret:
        raise ValueError("无法编码图像为JPEG格式")
    base64_str = base64.b64encode(buf).decode('utf-8')
    image_data_url = f"data:image/jpeg;base64,{base64_str}"

    response = client.chat.completions.create(
        model="qwen3-vl-plus",
        messages=[
            {"role": "user","content": [
                {"type": "image_url",
                "image_url": {"url": image_data_url}},
                {"type": "text", "text": "看看纸上写了什么"},
            ]}
        ]
    )
    message = response.choices[0].message
    message.content
    print(message.content)

if __name__ == "__main__":
    main()
