"""로컬 VLM(Qwen3.6-35B-A3B + mmproj)으로 이미지 설명 — UI 스크린샷 검수/공작물 이음 판정 공용."""
import base64, sys, time
import cv2
from openai import OpenAI
img = cv2.imread(sys.argv[1])
if len(sys.argv) > 3:   # crop x0,y0,x1,y1
    x0, y0, x1, y1 = map(int, sys.argv[3].split(","))
    img = img[y0:y1, x0:x1]
h, w = img.shape[:2]
s = 1280 / max(h, w)
if s < 1:
    img = cv2.resize(img, (int(w * s), int(h * s)))
b64 = base64.b64encode(cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 88])[1]).decode()
q = sys.argv[2] if len(sys.argv) > 2 else "이 화면을 자세히 설명해줘."
t = time.time()
r = OpenAI(base_url="http://127.0.0.1:8080/v1", api_key="none").chat.completions.create(
    model="weldbot-llm", max_tokens=700, temperature=0.2,
    messages=[{"role": "user", "content": [{"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{b64}"}},
                                           {"type": "text", "text": q}]}])
print(r.choices[0].message.content)
print(f"[{time.time()-t:.1f}s, prompt {r.usage.prompt_tokens} tok]")
