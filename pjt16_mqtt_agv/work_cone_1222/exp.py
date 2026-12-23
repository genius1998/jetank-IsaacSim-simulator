import torch,sys
sd={k:(v.float() if v.is_floating_point() else v) for k,v in torch.load(sys.argv[1],map_location='cpu').items()}
torch.save(sd,r'C:\Users\SSAFY\Downloads\pjt16_mqtt_agv\jetank_upload\models\cone_real.pth',_use_new_zipfile_serialization=False)
