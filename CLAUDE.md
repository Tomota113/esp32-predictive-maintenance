# maintenance_moteur

## Rôle
Maintenance prédictive industrielle : ESP32 + TinyML + MLOps.

## Stack
C++17 embarqué (PlatformIO, ESP32), Python pour la partie MLOps.

## Lancer
```bash
cd maintenance_moteur && pio run -e esp32dev -t upload
```

## Tester
```bash
cd maintenance_moteur && make clean && make test
python3 -m unittest discover -s mlops/tests -v
```
