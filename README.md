DEPLOY
git clone https://github.com/LuGia1989/T2-thermal-dockeriamge.git
cd T2-thermal-dockeriamge/
./deploy-dockerhub.sh
docker image ls
docker ps

BUILD OPENPI FOR GPU TEST
./openpi.sh setup
Note: /demos/openpi-so101/data
./openpi.sh build

SETUP PAGE
docker exec -it ros2-thermal-allfiles bash
python3 soak_ui.py
ssh -L 8080:localhost:8080 ampere@ipaddress
