"""Saved camera frames and battery crops for Qwen reference evidence."""
from pathlib import Path
from PIL import Image

REFERENCES = {
    'd405-01': {'label':'图1 · 完整成功 · 首次远景', 'box':[266,46,350,137]},
    'd405-02': {'label':'图2 · 完整成功 · 接近近景', 'box':[245,57,457,353]},
    'd405-03': {'label':'图3 · 夹持确认 · 首次远景', 'box':[329,29,435,132]},
    'd405-04': {'label':'图4 · 夹持确认 · 接近近景', 'box':[232,68,444,363]},
    'demoday-d435-first': {'label':'demoday · D435 · 首次观察', 'box':[510,180,620,266]},
    'demoday-d405-first': {'label':'demoday · D405 · 近处观察', 'box':[192,137,303,226]},
}


def reference_image(identity):
    if identity not in REFERENCES:raise ValueError('Unknown D405 reference image')
    path=Path(__file__).resolve().parents[1]/'web/public/grasp-reference'/(identity+'.png')
    with Image.open(path) as image:return image.crop(REFERENCES[identity]['box']).convert('RGB')


def reference_pair(identity):
    crop=reference_image(identity)
    path=Path(__file__).resolve().parents[1]/'web/public/grasp-reference'/(identity+'.png')
    with Image.open(path) as image:scene=image.convert('RGB')
    scene.info['qwen_reference_label']=('REFERENCE full scene — '+REFERENCES[identity]['label']+
        '. Use this image for the battery position relative to its bay and surrounding scene. Locate the target in CURRENT, not in this reference.')
    crop.info['qwen_reference_label']=('REFERENCE battery crop from the same scene — '+REFERENCES[identity]['label']+
        '. Use this image for the visible battery end face and connected handle shape. This is a crop of the preceding reference, not a second target.')
    return [scene,crop]
