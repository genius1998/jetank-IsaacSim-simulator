import torch,sys
a=torch.load(r'C:\Users\SSAFY\isaac\repo_light\jetank_models\lighting\lineseg_v3.pth',map_location='cpu'); b=torch.load(sys.argv[1],map_location='cpu')
torch.save({'seg':{k:v.cpu() for k,v in a.items()},'angle':{k:v.cpu() for k,v in b.items()}},r'C:\Users\SSAFY\Downloads\pjt16_mqtt_agv\jetank_upload\models\road_sim.pth',_use_new_zipfile_serialization=False)
