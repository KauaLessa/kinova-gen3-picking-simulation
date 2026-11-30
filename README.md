# Kinova Gen3 no MuJoCo

## Índice

- [Overview](#overview)
- [Estrutura de pastas](#estrutura-de-pastas)
  - [`src/`: scripts](#src--scripts) · [`helpers/`](#helpers--scripts-de-diagnóstico) · [`kinematics/`](#kinematics--cinemática) · [`tests/`](#tests--validações) · [`analysis/`](#analysis--análise-da-cinemática-diferencial) · [`figures/`](#figures--dados-e-gráficos-gerados) · [`scenarios/`](#scenarios--controle-de-velocidade-parte-d) · [`simulation/`](#simulation--modelo-e-cenas)
- [Cenas](#cenas)
- [Como executar](#como-executar)
  - [Instalação (passos 1 a 5)](#1-obter-o-código)
  - [Primeira etapa: limites das juntas e movimento coordenado (passos 6 e 7)](#6-rodar-a-demonstração-dos-limites-das-juntas)
  - [Parte A: cinemática direta (passo 8)](#8-validar-a-cinemática-direta-parte-a)
  - [Parte B: cinemática inversa (passos 10 e 11)](#10-testar-a-cinemática-inversa-parte-b)
  - [Parte C: jacobiana, singularidades e manipulabilidade (passos 9, 12, 13 e 14)](#12-analisar-as-singularidades-parte-c)
  - [Parte D: cenários com controle de velocidade (passo 15)](#15-rodar-os-cenários-com-controle-de-velocidade-parte-d)
- [Uso de IA](#uso-de-ia)
- Outros documentos: [relatório](REPORT.md) e [diário de IA](IA.md)

## Overview

Este projeto foi feito na disciplina de Robótica (ECOM062) do curso de Engenharia de Computação da UFAL. O simulador é o **MuJoCo** (versão 3.17.0), e o robô é o **Kinova Gen3**, um manipulador de 7 graus de liberdade, com modelo do *MuJoCo Menagerie*. O cenário é um armazém: o robô fica diante de uma estante de três prateleiras com caixas, e a caixa azul da prateleira do meio é o alvo.

O projeto tem duas etapas:

**1. Simulação física (Projeto 1).** Colocar o robô para funcionar no simulador:
1. **Cenário coerente** com o uso do robô, com objetos além do chão (a estante com as caixas).
2. **Mover cada junta individualmente por código**, mostrando a sua faixa de movimento (`src/limits_demo.py`).
3. **Fazer pelo menos um movimento coordenado** que faça sentido no cenário. O braço sai de uma pose recolhida, vira a base e estende o braço até a mão ficar perto da caixa azul, e depois volta (`src/main.py`).
4. **Declarar o uso de IA** (seção "Uso de IA").

**2. Cinemática e controle de velocidade (avaliação final).** Modelar a cinemática do mesmo robô e comandar as juntas por velocidade:
- **Parte A:** cinemática direta por DH, validada contra o simulador (`kinematics/fkine.py`, `tests/fkine_validation.py`).
- **Parte B:** cinemática inversa numérica (DLS), com múltiplas soluções, tratamento de pose inalcançável e de limite de junta, e teste de ida e volta (`kinematics/ikine.py`, `tests/ikine_roundtrip.py`, `src/ik_solutions_demo.py`).
- **Parte C:** jacobiana, singularidades, manipulabilidade, mapa de `w` e elipsoides (`kinematics/jacobian.py`, `analysis/`, `src/singularity_demo.py`).
- **Parte D:** três cenários com as juntas comandadas em velocidade por *resolved-rate* (`scenarios/`).

Os resultados e a discussão estão no **[relatório](REPORT.md)**, e o uso de IA nesta etapa está no **[diário de IA](IA.md)**.

Controle de força e pegar objetos não fazem parte do projeto (o modelo não tem garra).

## Estrutura de pastas

```
kinova-gen3-picking/
├── README.md
├── REPORT.md
├── IA.md
├── requirements.txt
├── .gitignore
├── src/
│   ├── common.py
│   ├── limits_demo.py
│   ├── main.py
│   ├── ik_solutions_demo.py
│   ├── singularity_demo.py
│   └── smoke_test.py
├── helpers/
│   ├── sweep_joints.py
│   └── j1_diag.py
├── kinematics/
│   ├── fkine.py
│   ├── jacobian.py
│   ├── ikine.py
│   ├── manipulability.py
│   └── limits.py
├── tests/
│   ├── fkine_validation.py
│   ├── jacobian_validation.py
│   └── ikine_roundtrip.py
├── analysis/
│   ├── singularities.py
│   ├── manipulability_map.py
│   └── ellipsoids.py
├── figures/
│   ├── fkine_validation.csv
│   ├── ikine_roundtrip.csv
│   ├── singularities.csv
│   ├── w_map.png
│   ├── ellipsoids.png
│   ├── scenario1.csv, scenario1.png
│   ├── scenario2_pinv.csv, scenario2_dls.csv, scenario2.png
│   └── scenario3_without.csv, scenario3_with.csv, scenario3.png
├── scenarios/
│   ├── controller.py
│   ├── trajectory.py
│   ├── plots.py
│   ├── scenario1_line.py
│   ├── scenario2_singularity.py
│   └── scenario3_nullspace.py
└── simulation/
    ├── velocity_model.py
    ├── shelf_scene.xml
    ├── limits_scene.xml
    ├── gen3.xml
    ├── scene.xml
    ├── assets/
    ├── LICENSE
    ├── README.md
    ├── CHANGELOG.md
    └── gen3.png
```

### Raiz

| Arquivo | Para que serve |
|---|---|
| `REPORT.md` | Relatório da avaliação final: as tabelas das Partes A e B, as singularidades, o mapa de `w`, os elipsoides, as figuras dos cenários e a discussão. |
| `IA.md` | Diário de IA da avaliação final, com os episódios de intervenção e a evidência. |
| `requirements.txt` | Dependências do Python: `mujoco`, `numpy` e `matplotlib`, com versões fixadas. |
| `.gitignore` | Ignora arquivos gerados (`MUJOCO_LOG.TXT`, `__pycache__/`, ambientes virtuais, arquivos de editor). |

### `src/` — scripts

| Arquivo | Para que serve |
|---|---|
| `limits_demo.py` | **Requisito 2.** Move cada uma das 7 juntas, uma de cada vez, do início até o limite inferior, até o superior e de volta. Mostra na tela e no terminal o nome da junta e seus limites. Usa a cena `limits_scene.xml`. |
| `main.py` | **Requisito 3.** Movimento coordenado na cena da estante: `REST → APPROACH → REST`, com quatro juntas se movendo ao mesmo tempo. Mostra na tela a distância da mão até a caixa azul. |
| `common.py` | Peças compartilhadas pelos dois scripts: nomes das juntas, colocar o robô numa pose (`place_at`), avançar a simulação (`step`, `hold`) e mover todas as juntas juntas por interpolação linear (`move_to`). |
| `ik_solutions_demo.py` | **Parte B.** Várias soluções da cinemática inversa para a mesma pose da ferramenta (a `APPROACH`, diante da caixa azul): a original, o cotovelo para a esquerda e para a direita e o punho invertido. Cada uma vem de um chute inicial diferente, e o robô passa por todas na cena da estante. |
| `singularity_demo.py` | **Parte C.** Uma singularidade de fronteira no simulador: na cena do pedestal, o braço estica na horizontal até `joint_4 = joint_6 = 0`. Mostra na tela `w`, σ_min e κ, e uma seta vermelha na ferramenta, na direção em que ela menos consegue se mover; com o braço esticado, a seta aponta ao longo do braço. |
| `smoke_test.py` | Teste simples de instalação: carrega `simulation/scene.xml` e lista as juntas com seus limites. |

### `helpers/` — scripts de diagnóstico

Scripts usados durante o desenvolvimento para verificar colisões. Não fazem parte da simulação entregue e não são necessários para rodá-la. Foram mantidos como evidência do que está descrito na seção "Uso de IA". Ambos foram escritos em uma etapa anterior, em que a pose inicial era outra (`HOME`, e não o `REST` atual).

| Arquivo | Para que serve |
|---|---|
| `sweep_joints.py` | Move as juntas na cena da estante, a partir do `HOME`, e mede a folga até os obstáculos, os contatos e o erro de acompanhamento de cada junta. Foi com ele que a `joint_1` travada apareceu, como um erro de acompanhamento grande. |
| `j1_diag.py` | Diagnostica o travamento da `joint_1`: comanda a junta e imprime o ângulo, a força do motor e a força de contato entre `base_link` e `shoulder_link`. |

Como as cenas atuais já têm a exclusão de contato, os dois scripts hoje mostram a `joint_1` livre. Para ver o problema original, basta remover o `<exclude>` do `simulation/shelf_scene.xml` e rodar `python helpers/j1_diag.py`: a `joint_1` fica presa perto de 0 e a força de contato chega a cerca de 1,8 × 10⁶ N.

### `kinematics/` — cinemática

| Arquivo | Para que serve |
|---|---|
| `fkine.py` | Cinemática direta por **DH clássico**, com a tabela do fabricante (User Guide Gen3 R07, tabela 94). `fkine(q)` recebe os 7 ângulos em radianos e devolve a pose da ferramenta (matriz 4×4) no referencial da base. O último referencial do DH coincide com o `pinch_site` do modelo. `frames(q)` devolve todos os referenciais intermediários. |
| `jacobian.py` | Jacobiana **geométrica** 6×7 no **referencial da base**, para o `pinch_site`: linhas 0 a 2 dão a velocidade linear (m/s) e 3 a 5 a angular (rad/s). Cada coluna é `[z × (p − o); z]`, com o eixo `z` e um ponto `o` da junta tirados de `frames`. |
| `ikine.py` | Cinemática inversa **numérica por DLS** (mínimos quadrados amortecidos, λ = 0,05). Devolve `(q, ok, iterations)`: com `ok = False` (pose fora do alcance ou sem solução dentro dos limites), `q` é só a melhor tentativa. Entre as várias soluções do braço redundante, encontra a mais próxima do chute inicial `q0`. |
| `manipulability.py` | `manipulability(J)` devolve `w`, κ e σ_min pelos valores singulares de J. `w` é o produto dos σ, igual a `√det(JJᵀ)`, mas sem o NaN que a raiz dá quando o det sai levemente negativo por arredondamento na singularidade. |
| `limits.py` | Limites de posição das juntas (os do modelo, ≈ 0,01 rad mais conservadores que os da folha de dados) e limites de velocidade da folha de dados (1,39 rad/s nas juntas 1 a 4 e 1,22 rad/s nas juntas 5 a 7). |

### `tests/` — validações

| Arquivo | Para que serve |
|---|---|
| `fkine_validation.py` | Compara a `fkine` com a pose do `pinch_site` calculada pelo MuJoCo em 27 configurações e imprime o erro de posição (mm) e de orientação (graus). Critério: menos de 1 mm e 0,5°. |
| `jacobian_validation.py` | Compara a jacobiana com diferenças finitas da `fkine` e com a jacobiana do MuJoCo (`mj_jacSite`) em 13 configurações. |
| `ikine_roundtrip.py` | Teste de ida e volta: sorteia 200 configurações dentro dos limites e confere `fkine(ikine(fkine(q))) = fkine(q)`, comparando poses (e não ângulos, porque o braço é redundante). Também testa alvos sem solução, que devem dar `ok = False`. |

### `analysis/` — análise da cinemática diferencial

| Arquivo | Para que serve |
|---|---|
| `singularities.py` | Encontra as singularidades pela SVD da jacobiana: posto, σ_min, `w`, κ, a direção que "some" e a classe (de fronteira ou interna) de cada configuração candidata, mais uma amostragem aleatória que mostra quais condições bastam para perder posto. |
| `manipulability_map.py` | Mapa de `w` variando `joint_4` × `joint_6` (as outras juntas em 0), com as duas singularidades marcadas. |
| `ellipsoids.py` | Elipsoides de velocidade linear da ferramenta em três configurações: bem condicionada, intermediária e perto de singularidade. |

**Singularidades encontradas:**

| Configuração | Classe | O que se perde |
|---|---|---|
| `joint_4 = 0` (braço esticado) | de fronteira | a ferramenta não consegue se afastar mais do ombro (a direção ao longo do braço) |
| `joint_2 = 0` e `joint_6 = 0` (os eixos 1-3 e 5-7 alinhados ao mesmo tempo) | interna | um movimento lateral (y) combinado com uma rotação |

- **Um alinhamento sozinho não basta.** `joint_6 = 0` ou `joint_2 = 0` sozinhos **não** são singulares: a sétima junta (redundante) compensa o grau de liberdade perdido.
- **As singularidades exatas pedem uma condição extra** (`joint_3 = 0`, ou `joint_5 = 0` na interna). Sem ela, σ_min fica pequeno mas não zero, porque os deslocamentos laterais de 1,18 e 1,28 cm do DH deixam os eixos alinhados paralelos, mas sem coincidir. Zerando esses deslocamentos num teste, as duas viram singularidades exatas.

### `figures/` — dados e gráficos gerados

| Arquivo | Para que serve |
|---|---|
| `fkine_validation.csv` | Tabela da validação da cinemática direta, gerada por `tests/fkine_validation.py`. |
| `ikine_roundtrip.csv` | Um caso por linha do teste de ida e volta da cinemática inversa, gerado por `tests/ikine_roundtrip.py`. |
| `singularities.csv` | As configurações candidatas e as suas medidas, gerado por `analysis/singularities.py`. |
| `w_map.png` | O mapa de `w`, gerado por `analysis/manipulability_map.py`. |
| `ellipsoids.png` | Os três elipsoides, gerado por `analysis/ellipsoids.py`. |
| `scenario*.csv`, `scenario*.png` | Os dados medidos no simulador (um passo de 2 ms por linha) e a figura de três painéis de cada cenário da Parte D. |

### `scenarios/` — controle de velocidade (Parte D)

As juntas são comandadas **em velocidade** pelo *resolved-rate* em malha fechada, `q̇ = J†(ẋ_d + K·e)`, com K = 5 s⁻¹ (o erro cai pela metade a cada ≈ 0,14 s).

| Arquivo | Para que serve |
|---|---|
| `controller.py` | O controlador (`tracking_command`), a pseudoinversa e a DLS (`resolved_rate`), o tratamento dos limites (`limit_velocities`) e o laço de controle (`run`), que roda um ciclo por passo do simulador (500 Hz) e registra o que é medido. |
| `trajectory.py` | Perfil de velocidade trapezoidal. |
| `plots.py` | CSV e figura de três painéis: juntas (`q` e `q̇` com os limites tracejados), ferramenta (posição e `‖v‖`, desejados × medidos, e o erro de posição e de orientação) e manipulabilidade (`w` e σ_min), com os instantes críticos marcados. No cenário 2, acrescenta um detalhe ampliado de 50 ms de `q̇`. |
| `scenario1_line.py` | **Cenário 1.** Reta de 30 cm em y, diante da estante, em perfil trapezoidal (0,1 m/s), mantendo a orientação. Pseudoinversa. |
| `scenario2_singularity.py` | **Cenário 2.** A referência vai em linha reta até 10 mm **além** do alcance (braço e punho esticados) e volta. Roda com a pseudoinversa e com a DLS a partir do mesmo início. |
| `scenario3_nullspace.py` | **Cenário 3.** A mão fica parada na pré-pega diante da caixa azul, e o braço se reconfigura pelo espaço nulo para aumentar `w`: `q̇ = J†(K·e) + (I − J†J)·k0·∇w`. Roda sem (k0 = 0) e com (k0 = 20) o termo do espaço nulo. |

**Modo de velocidade no MuJoCo** (`simulation/velocity_model.py`): a cena é lida com `MjSpec`, e cada atuador de posição vira um atuador `velocity` (torque = `kv·(q̇_comando − q̇)`), com os mesmos ganhos do modelo e o `ctrlrange` nos limites de velocidade da folha de dados. Os arquivos `.xml` não mudam. Também se liga a **compensação de gravidade** nos elos: sem ela, um atuador de velocidade só faz força quando há erro de velocidade, e o braço afunda (231 mm em 3 s num teste). A compensação é ideal, porque usa as massas exatas do modelo.

**O que o controlador faz nos limites:**
- **Velocidade:** se alguma junta passaria do limite, o vetor `q̇` inteiro é **escalado** pelo mesmo fator. A ferramenta mantém a direção e só fica mais lenta; a realimentação recupera o atraso depois. O simulador também corta qualquer comando acima do limite (`ctrlrange`).
- **Posição:** uma junta a menos de 0,03 rad do limite que tenta ir para fora **para** (`q̇ = 0`).

**DLS do cenário 2:** `q̇ = Jᵀ(JJᵀ + λ²I)⁻¹(ẋ_d + K·e)`, com λ variável: `λ² = λ_max²·(1 − (σ_min/ε)²)` quando σ_min < ε = 0,05, e λ = 0 fora disso (λ_max = 0,1). Longe da singularidade, a DLS é igual à pseudoinversa e não cria erro; perto dela, o amortecimento cresce suavemente e limita `q̇`.

**Resultados (medidos no simulador):**

| Cenário | Resultado |
|---|---|
| 1. Reta | Erro máximo de 0,59 mm e 0,03°; ‖v‖ medida acompanha o trapézio (pico de 0,102 m/s); `q̇` máximo de 0,43 rad/s, sem saturar; `w` entre 0,038 e 0,061. |
| 2. Pseudoinversa | Pede até ≈ 3 × 10⁵ rad/s (saturado pelo controlador); os comandos trocam de sinal centenas de vezes perto da singularidade; a velocidade **medida** passa do limite (2,31 rad/s na `joint_3`, em 52 de 4375 passos); erro máximo de 10,8 mm e **7,9° de orientação** (a ferramenta gira na passagem). O detalhe ampliado no fim da figura mostra o comando trocando de sinal a cada passo de 2 ms. Perto da singularidade, a pseudoinversa é muito sensível a diferenças mínimas no estado inicial: com a janela aberta (com a espera de 5 s antes), o pico medido foi de 2,16 rad/s. O comportamento é o mesmo, mas os números de pico variam um pouco entre execuções. |
| 2. DLS | Pede no máximo 4,05 rad/s; os `q̇` ficam suaves e dentro dos limites; erro máximo de 30,5 mm (a ferramenta demora a sair da pose esticada na volta) e 0,12° de orientação. Os dois voltam a 0,27 mm. |
| 3. Espaço nulo | Com k0 = 20, `w` vai de 0,032 para 0,066 em 8 s e uma junta gira 83°, enquanto a mão fica a 0,34 mm do alvo. Sem o termo (k0 = 0), nada se mexe. |

Nos cenários, o erro de ≈ 0,3 mm que sobra é o arredondamento do DH (Parte A): o controlador usa o modelo, e o erro é medido no `pinch_site` do simulador.

### `simulation/` — modelo e cenas

A pasta é uma cópia achatada do modelo `kinova_gen3` do MuJoCo Menagerie, mais as duas cenas do projeto. Ela foi achatada porque um `<include>` entre pastas falha com o `meshdir` do modelo.

| Arquivo | Para que serve |
|---|---|
| `shelf_scene.xml` | Cena do movimento coordenado: robô no chão, estante com três prateleiras e três caixas (a azul do meio é o alvo). |
| `limits_scene.xml` | Cena da demonstração dos limites: o robô fica sobre um pedestal fixo, para que a `joint_2` percorra toda a sua faixa sem bater no chão. |
| `gen3.xml` | Modelo do robô (Menagerie, sem alterações). |
| `scene.xml` | Chão, céu e luz do Menagerie, que a `shelf_scene.xml` reaproveita. |
| `assets/` | Malhas 3D (`.stl`) dos elos do robô. |
| `LICENSE`, `README.md`, `CHANGELOG.md`, `gen3.png` | Arquivos originais do Menagerie, mantidos pela licença e como referência. |

As duas cenas têm um `<contact><exclude>` entre `base_link` e `shoulder_link`: as malhas de colisão desses dois elos se sobrepõem 1,2 cm no modelo original e geram uma força enorme que trava a `joint_1`.

## Cenas

O projeto tem duas cenas próprias em `simulation/` e usa também a cena original do Menagerie. Nos cenários da Parte D, as mesmas cenas são carregadas com atuadores de velocidade (`simulation/velocity_model.py`), sem alterar os arquivos.

### `shelf_scene.xml` — armazém

Representa um armazém: o robô fica no chão, em frente a uma estante de três prateleiras com uma caixa em cada uma. A caixa azul, na prateleira do meio, é o alvo: o braço sai de uma pose recolhida e se aproxima dela. As outras duas caixas servem de obstáculos, para mostrar que o braço passa sem tocar em nada. É usada pelo `main.py` (o movimento coordenado), pelo `ik_solutions_demo.py` e pelos cenários 1 e 3.

### `limits_scene.xml` — pedestal

Uma cena mais simples, sem estante nem caixas: o robô fica sobre um pedestal fixo, acima do chão. O pedestal existe porque, no chão, a `joint_2` bateria nele antes de chegar ao seu limite. Assim, o braço tem espaço livre em volta. É usada pelo `limits_demo.py` (os limites de cada junta), pelo `singularity_demo.py` (o braço esticado na horizontal) e pelo cenário 2.

### `scene.xml` — cena original do Menagerie

Só chão, céu e luz, com o robô sozinho. É usada pelo `smoke_test.py` e pelas validações de `tests/`, e é reaproveitada pela `shelf_scene.xml`.

## Como executar

Requisitos: Python 3 (o projeto foi desenvolvido com Python 3.14, no Windows 11).

Todos os comandos abaixo são rodados **a partir da pasta `kinova-gen3-picking/`**, com o ambiente virtual ativado. Os scripts de `tests/`, `analysis/` e `scenarios/` também podem ser rodados como módulo (por exemplo, `python -m scenarios.scenario1_line`).

### 1. Obter o código

```bash
git clone <URL-DO-REPOSITORIO>
cd kinova-gen3-picking
```

### 2. Criar o ambiente virtual

```bash
python -m venv .venv
```

### 3. Ativar o ambiente virtual

- Windows (PowerShell): `.venv\Scripts\Activate.ps1`
- Windows (cmd): `.venv\Scripts\activate.bat`
- Linux e macOS: `source .venv/bin/activate`

### 4. Instalar as dependências

```bash
pip install -r requirements.txt
```

Isso instala `mujoco==3.17.0`, `numpy==2.5.4` e `matplotlib==3.11.2`.

### 5. Testar a instalação (opcional)

```bash
python src/smoke_test.py
```

O script carrega o robô e imprime os nomes das 7 juntas com seus limites. Se a lista aparecer sem erro, o MuJoCo está funcionando.

### 6. Rodar a demonstração dos limites das juntas

```bash
python src/limits_demo.py
```

### 7. Rodar o movimento coordenado

```bash
python src/main.py
```

### 8. Validar a cinemática direta (Parte A)

```bash
python tests/fkine_validation.py
```

Compara a `fkine` (DH clássico, em `kinematics/fkine.py`) com a pose do `pinch_site` no MuJoCo em 27 configurações (home, cada junta em cada limite e 10 aleatórias). Imprime a tabela de erros e salva `figures/fkine_validation.csv`.

### 9. Validar a jacobiana (Parte C1)

```bash
python tests/jacobian_validation.py
```

Compara a jacobiana geométrica com diferenças finitas da `fkine` (critério: diferença < 10⁻⁵) e com a do MuJoCo.

### 10. Testar a cinemática inversa (Parte B)

```bash
python tests/ikine_roundtrip.py
```

Roda o teste de ida e volta com 200 configurações (≈ 10 s), imprime a taxa de sucesso, os erros máximos e a média de iterações, e salva `figures/ikine_roundtrip.csv`. No fim, mostra que alvos sem solução dão `ok = False`.

### 11. Ver as múltiplas soluções da cinemática inversa (Parte B)

```bash
python src/ik_solutions_demo.py
```

Calcula 4 soluções para a mesma pose da ferramenta e leva o robô por elas na cena da estante (≈ 30 s). Entre uma solução e outra, a mão sai do alvo e volta, porque o movimento é interpolado no espaço das juntas. Em cada solução, mostra na tela a distância da ferramenta ao alvo: ≈ 4 mm, porque os atuadores de posição não compensam a gravidade e o braço afunda um pouco (sem gravidade, cai para ≈ 0,3 mm).

### 12. Analisar as singularidades (Parte C)

```bash
python analysis/singularities.py
```

Imprime a tabela das configurações candidatas e a amostragem aleatória, e salva `figures/singularities.csv`.

### 13. Ver uma singularidade no simulador (Parte C)

```bash
python src/singularity_demo.py
```

O braço estica na horizontal sobre o pedestal (≈ 12 s), com `w`, σ_min e κ na tela e uma seta vermelha na direção em que a ferramenta menos consegue se mover. No fim, `w` cai a ≈ 10⁻⁶ (não a zero exato, porque o braço afunda um pouco com a gravidade e a `joint_4` não fica em 0 exato).

### 14. Gerar o mapa de `w` e os elipsoides (Parte C)

```bash
python analysis/manipulability_map.py
python analysis/ellipsoids.py
```

Salvam `figures/w_map.png` (≈ 10 s) e `figures/ellipsoids.png`.

### 15. Rodar os cenários com controle de velocidade (Parte D)

```bash
python scenarios/scenario1_line.py
python scenarios/scenario2_singularity.py
python scenarios/scenario3_nullspace.py
```

Cada um abre o visualizador e espera **5 s** parado, com uma contagem regressiva na tela, para dar tempo de enquadrar a cena; nos cenários 2 e 3, há também uma pausa de 2 s entre as duas execuções. Durante o movimento, o canto da tela mostra o nome da execução, o tempo, `w`, σ_min, o erro e a velocidade da ferramenta. Os movimentos rodam em tempo real (≈ 5 s, 2 × 9 s e 2 × 8 s). No fim, o script salva o CSV e a figura em `figures/` e deixa a janela aberta até ser fechada. Com `--no-viewer` (por exemplo, `python scenarios/scenario2_singularity.py --no-viewer`), não há janela nem espera: o script só calcula e salva os arquivos.

## Uso de IA

Na avaliação final, o uso de IA está registrado em detalhe no **[diário de IA](IA.md)**: os episódios em que a saída da IA estava errada ou inadequada e foi corrigida pelo aluno, com a evidência (o prompt, a resposta, o diff), os erros da IA pegos por testes e o que a IA sozinha não fez. Esta seção descreve o uso na primeira etapa.

### Ferramentas e para quê

Foi utilizado o **Claude Code** durante todo o projeto: com o modelo Claude Sonnet 5.5 até 2026-10-29, e com o Claude Opus 5.5 a partir de 2026-10-30 (incluindo toda a avaliação final). Na primeira etapa, ele foi usado para:

- explicar como o MuJoCo funciona (`MjModel` e `MjData`, `qpos`/`ctrl`, atuadores de posição) e como é a estrutura do MJCF antes de escrever código;
- montar o ambiente e escrever os arquivos de cena e os scripts, sempre em passos curtos e com explicação de cada trecho;
- criar scripts de verificação, sem janela, que medem contatos e folga entre o robô e a cena.

A pose final do movimento coordenado **não** foi calculada pela IA: ela foi encontrada manualmente, movendo os sliders do visualizador, e a IA apenas verificou o resultado (a mão para a 11,1 cm da face da caixa, com a ferramenta horizontal).

### Um exemplo em que a IA ajudou de verdade

Ao testar a sequência de movimentos, a `joint_1` não girava. A IA escreveu os scripts `helpers/sweep_joints.py`, que mede o erro de acompanhamento de cada junta e expôs a `joint_1` presa, e `helpers/j1_diag.py`, que lê os contatos a cada passo da simulação. Com eles, descobriu que `base_link` e `shoulder_link` estavam em contato permanente, com uma força da ordem de 1,8 × 10⁶ N. A causa era uma sobreposição de 1,2 cm entre as malhas de colisão do próprio modelo do Menagerie, e não um erro no código do projeto. A correção foi excluir esse par de contato nas duas cenas. Sem a ferramenta, o problema provavelmente seria procurado por muito tempo no lugar errado.

Esses scripts foram rodados em um estágio mais inicial do projeto, em que a pose inicial era outra (`HOME`). Como as cenas atuais já têm a exclusão de contato, hoje eles não reproduzem mais o travamento; a seção sobre `helpers/` explica como reproduzi-lo.

### Um exemplo em que a IA errou

Ao decidir como organizar os arquivos do robô, a IA afirmou que copiar o modelo para a pasta da cena permitiria um `<include>` simples entre as cenas, sem ter testado. Ao executar, o carregamento falhou: o `<include>` entre pastas diferentes quebra o caminho das malhas (`meshdir`). O erro foi percebido porque o programa falhou ao rodar, e a solução foi achatar as pastas em `scene/`. A lição foi que uma afirmação da IA sobre o comportamento de uma ferramenta precisa ser testada antes de ser aceita.