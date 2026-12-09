# Fusão sensorial do MPU6050 com filtro de Kalman

Projeto didático para estimar a inclinação de uma IMU MPU6050 por meio de fusão sensorial. Um filtro de Kalman (KF) combina o ângulo obtido pelo acelerômetro com a velocidade angular medida pelo giroscópio, reduzindo o ruído do primeiro e o erro acumulado da integração do segundo.

## Identificação

- **Aluno:** Vitor Uchikawa
- **Matrícula:** 202601423

O repositório inclui:

- uma implementação genérica do filtro de Kalman em Python;
- uma simulação com análise do erro quadrático médio (EQM);
- leitura e visualização do ângulo em tempo real pela porta serial;
- uma rotina de coleta e análise de dados para calibração;
- firmwares para ESP32 com Arduino e para STM32F446;
- relatório e slides da apresentação em `docs/`.

## Documentação e apresentação

- **Vídeo da apresentação:** [https://youtu.be/38TkMYhwtKA](https://youtu.be/38TkMYhwtKA)
- **Slides da apresentação:** [`docs/presentation.pdf`](docs/presentation.pdf)
- **Relatório:** [`docs/report.pdf`](docs/report.pdf)

## Como funciona

O filtro estima o vetor de estado

```text
x = [ângulo, viés do giroscópio]ᵀ
```

O giroscópio fornece a entrada usada na predição, enquanto o ângulo calculado pelo acelerômetro é usado na correção:

```text
ângulo do acelerômetro = atan2(Ay, Az)
```

Para um intervalo de amostragem `dt`, o modelo utiliza as matrizes:

```text
A = [[1, -dt],     B = [[dt],     C = [[1, 0]]
     [0,   1]]          [ 0]]
```

Assim, o filtro compensa o viés do giroscópio e reduz tanto o ruído instantâneo do acelerômetro quanto o erro acumulado da integração do giroscópio. A implementação está em [`src/mpu6050_kalman_filter/kalman.py`](src/mpu6050_kalman_filter/kalman.py).

## Requisitos

Para executar a aplicação Python:

- Python 3.12 ou superior;
- `pip`, incluído na instalação do Python;
- um ambiente com interface gráfica para as visualizações do Matplotlib.

As instruções deste README consideram o Windows e o PowerShell.

O hardware é opcional para a simulação. Para a execução ao vivo são necessários um MPU6050 e uma das plataformas presentes em `firmware/`:

- ESP32 DOIT DevKit V1 com Arduino/PlatformIO; ou
- STM32F446 com HAL, FreeRTOS e STM32CubeMX.

## Instalação e execução da simulação

1. Copie a URL HTTPS exibida na opção **Code/Clone** e clone o repositório:

```powershell
git clone https://github.com/Vuchikawa/mpu6050-kalman-filter.git
cd mpu6050-kalman-filter
```

2. Crie e ative um ambiente virtual com Python 3.12:

```powershell
py -3.12 -m venv .venv
.venv\Scripts\Activate.ps1
```

3. Instale o projeto e todas as dependências declaradas em `pyproject.toml`:

```powershell
python -m pip install --upgrade pip
python -m pip install -e .
```

Ao abrir outro terminal, entre novamente na pasta do projeto e reative o ambiente:

```powershell
cd mpu6050-kalman-filter
.venv\Scripts\Activate.ps1
```

### Executar a simulação

A simulação não exige o sensor. Ela gera um movimento senoidal, adiciona ruído sintético às medições e compara:

- o ângulo real;
- a leitura do acelerômetro;
- a integração do giroscópio;
- a estimativa do filtro de Kalman.

Com o ambiente virtual ativado, execute:

```powershell
python -m mpu6050_kalman_filter.cli.simulate
```

Também é possível usar o comando instalado junto com o pacote:

```powershell
mpu-simulate
```

O programa imprime o EQM de cada estimativa e abre uma figura interativa. O controle deslizante permite observar as distribuições da predição, da medição e da correção em cada instante.

## Comunicação com o sensor

Os firmwares enviam uma amostra JSON por linha pela serial, a `115200` baud:

```json
{"Ax": -0.04, "Ay": 0.06, "Az": 9.90, "Gx": -0.056, "Gy": 0.005, "Gz": -0.002, "T": 23.85}
```

As grandezas esperadas pela aplicação são:

| Campo            | Descrição                         | Unidade |
| ---------------- | --------------------------------- | ------- |
| `Ax`, `Ay`, `Az` | aceleração nos três eixos         | m/s²    |
| `Gx`, `Gy`, `Gz` | velocidade angular nos três eixos | rad/s   |
| `T`              | temperatura do sensor             | °C      |

A classe `SerialSource` valida cada linha recebida e, quando há dados acumulados no buffer, mantém a amostra completa mais recente.

## Montagem e firmware

Faça as conexões com o circuito desligado. Alimente o MPU6050 com `3,3 V` e conecte `AD0` ao GND para usar o endereço I²C `0x68`.

### ESP32 com Arduino

O firmware PlatformIO está em `firmware/esp32-arduino`.

| MPU6050 | ESP32     | Função          |
| ------- | --------- | --------------- |
| `VCC`   | `3V3`     | alimentação     |
| `GND`   | `GND`     | terra comum     |
| `SDA`   | `GPIO 21` | dados I²C       |
| `SCL`   | `GPIO 22` | clock I²C       |
| `AD0`   | `GND`     | endereço `0x68` |

Instale o PlatformIO, conecte o ESP32 por USB e execute:

```powershell
cd firmware/esp32-arduino
pio run --target upload
pio device monitor
```

O monitor serial está configurado para `115200` baud.

### STM32F446

O firmware STM32CubeMX está em `firmware/stm32-cube`.

| MPU6050 | STM32F446 | Função          |
| ------- | --------- | --------------- |
| `VCC`   | `3V3`     | alimentação     |
| `GND`   | `GND`     | terra comum     |
| `SDA`   | `PB7`     | dados I²C       |
| `SCL`   | `PB6`     | clock I²C       |
| `AD0`   | `GND`     | endereço `0x68` |

A saída serial usa `PA2` (`TX`) e `PA3` (`RX`) a `115200` baud. Para compilar, instale o ARM GNU Toolchain, CMake e Ninja e execute:

```powershell
cd firmware/stm32-cube
cmake --preset Debug
cmake --build --preset Debug
```

Para gravar, conecte a placa pelo ST-LINK, abra o STM32CubeProgrammer e carregue o arquivo `build/Debug/stm32-cube.elf`.

## Calibração

Antes da coleta, deixe o sensor imóvel e apoiado em uma superfície estável. Confira as constantes no início de [`src/mpu6050_kalman_filter/cli/calibrate.py`](src/mpu6050_kalman_filter/cli/calibrate.py):

```python
PORT = "COM3"
BAUD_RATE = 115200
N_READINGS = 1500
OVERWRITE = False
CSV_PATH = Path("Data") / "raw" / "calibration.csv"
```

Crie o diretório de saída caso ele ainda não exista e execute no PowerShell:

```powershell
New-Item -ItemType Directory -Force Data\raw
python -m mpu6050_kalman_filter.cli.calibrate
```

Se o CSV não existir, o comando coleta as amostras pela serial e salva os dados. Se ele já existir e `OVERWRITE` for `False`, os dados existentes são somente carregados. Ao final são exibidas a média, a variância e o desvio-padrão das grandezas usadas na calibração.

Use os resultados para atualizar as constantes em [`src/mpu6050_kalman_filter/cli/live.py`](src/mpu6050_kalman_filter/cli/live.py):

- `GYRO_BIAS`: média de `Gx`;
- `GYRO_STD`: desvio-padrão de `Gx`;
- `AY_STD`: desvio-padrão de `Ay`;
- `AZ_STD`: desvio-padrão de `Az`.

## Execução em tempo real

Com o firmware gravado e o sensor conectado, configure `PORT` e `BAUD_RATE` no início de `cli/live.py`. No Windows a porta costuma ter o formato `COM3`.

Execute:

```powershell
python -m mpu6050_kalman_filter.cli.live
```

O gráfico mostra, em uma janela móvel de 10 segundos, o ângulo obtido pelo acelerômetro, a integração do giroscópio e a estimativa do filtro. Pressione `Ctrl+C` no terminal para encerrar e fechar a conexão serial.

## Estrutura do projeto

```text
.
├── docs/
│   ├── presentation.pdf     # Slides da apresentação
│   └── report.pdf           # Relatório do projeto
├── firmware/
│   ├── esp32-arduino/       # Firmware Arduino com PlatformIO
│   └── stm32-cube/          # Firmware STM32CubeMX com HAL e FreeRTOS
├── src/mpu6050_kalman_filter/
│   ├── cli/
│   │   ├── calibrate.py     # Coleta e estatísticas de calibração
│   │   ├── live.py          # Estimativa e gráfico em tempo real
│   │   └── simulate.py      # Simulação e validação estatística
│   ├── kalman.py            # Implementação do filtro de Kalman
│   └── sources.py           # Leitura e validação da comunicação serial
├── pyproject.toml
└── README.md
```

## Escopo

O projeto estima a rotação em torno do eixo X a partir de `Ay`, `Az` e `Gx`. Ele não realiza fusão completa de orientação em três dimensões e não estima yaw. Seu objetivo principal é demonstrar, de forma prática, a modelagem estatística, a calibração dos ruídos e as etapas de predição e correção do filtro de Kalman.
