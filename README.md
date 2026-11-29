# Kinova Gen3 no MuJoCo

## Overview

Este projeto foi feito na disciplina de Robótica do curso de Engenharia de Computação da UFAL, como atividade de código opcional (simulação física de robôs).

A proposta da atividade é colocar um robô para funcionar em um simulador físico: escolher a ferramenta, ler a documentação e resolver os problemas que aparecerem. Aqui o simulador é o **MuJoCo** (versão 3.17.0), e o robô é o **Kinova Gen3**, um manipulador de 7 graus de liberdade, com modelo do *MuJoCo Menagerie*.

Os requisitos da atividade são:

1. **Cenário coerente** com o uso do robô, com objetos além do chão. Aqui é um armazém: uma estante de três prateleiras com caixas.
2. **Mover cada junta individualmente por código**, mostrando sua faixa de movimento (limites).
3. **Fazer pelo menos um movimento coordenado**, com várias juntas ao mesmo tempo, que faça sentido no cenário. Aqui o braço sai de uma pose recolhida, vira a base e estende o braço até a mão ficar perto de uma caixa da prateleira do meio, e depois volta.
4. **Declarar o uso de IA** (seção abaixo).

Cinemática inversa, controle de força e pegar objetos não eram exigidos, e não foram implementados.

## Estrutura de pastas

```
kinova-gen3-picking/
├── README.md
├── requirements.txt
├── .gitignore
├── src/
│   ├── common.py
│   ├── limits_demo.py
│   ├── main.py
│   ├── ik_solutions_demo.py
│   └── smoke_test.py
├── helpers/
│   ├── sweep_joints.py
│   └── j1_diag.py
├── kinematics/
│   ├── fkine.py
│   ├── jacobian.py
│   ├── ikine.py
│   └── limits.py
├── tests/
│   ├── fkine_validation.py
│   ├── jacobian_validation.py
│   └── ikine_roundtrip.py
├── figures/
│   ├── fkine_validation.csv
│   └── ikine_roundtrip.csv
└── simulation/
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
| `requirements.txt` | Dependências do Python: `mujoco`, `numpy` e `matplotlib`, com versões fixadas. |
| `.gitignore` | Ignora arquivos gerados (`MUJOCO_LOG.TXT`, `__pycache__/`, ambientes virtuais, arquivos de editor). |

### `src/` — scripts

| Arquivo | Para que serve |
|---|---|
| `limits_demo.py` | **Requisito 2.** Move cada uma das 7 juntas, uma de cada vez, do início até o limite inferior, até o superior e de volta. Mostra na tela e no terminal o nome da junta e seus limites. Usa a cena `limits_scene.xml`. |
| `main.py` | **Requisito 3.** Movimento coordenado na cena da estante: `REST → APPROACH → REST`, com quatro juntas se movendo ao mesmo tempo. Mostra na tela a distância da mão até a caixa azul. |
| `common.py` | Peças compartilhadas pelos dois scripts: nomes das juntas, colocar o robô numa pose (`place_at`), avançar a simulação (`step`, `hold`) e mover todas as juntas juntas por interpolação linear (`move_to`). |
| `ik_solutions_demo.py` | **Parte B.** Várias soluções da cinemática inversa para a mesma pose da ferramenta (a `APPROACH`, diante da caixa azul): a original, o cotovelo para a esquerda e para a direita e o punho invertido. Cada uma vem de um chute inicial diferente, e o robô passa por todas na cena da estante. |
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
| `limits.py` | Limites de posição das juntas (os do modelo, ≈ 0,01 rad mais conservadores que os da folha de dados). |

### `tests/` — validações

| Arquivo | Para que serve |
|---|---|
| `fkine_validation.py` | Compara a `fkine` com a pose do `pinch_site` calculada pelo MuJoCo em 27 configurações e imprime o erro de posição (mm) e de orientação (graus). Critério: menos de 1 mm e 0,5°. |
| `jacobian_validation.py` | Compara a jacobiana com diferenças finitas da `fkine` e com a jacobiana do MuJoCo (`mj_jacSite`) em 13 configurações. |
| `ikine_roundtrip.py` | Teste de ida e volta: sorteia 200 configurações dentro dos limites e confere `fkine(ikine(fkine(q))) = fkine(q)`, comparando poses (e não ângulos, porque o braço é redundante). Também testa alvos sem solução, que devem dar `ok = False`. |

### `figures/` — dados e gráficos gerados

| Arquivo | Para que serve |
|---|---|
| `fkine_validation.csv` | Tabela da validação da cinemática direta, gerada por `tests/fkine_validation.py`. |
| `ikine_roundtrip.csv` | Um caso por linha do teste de ida e volta da cinemática inversa, gerado por `tests/ikine_roundtrip.py`. |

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

## Cenários

O projeto tem duas cenas próprias em `simulation/`, cada uma pensada para um dos requisitos, e usa também a cena original do Menagerie.

### `shelf_scene.xml` — armazém

Usada pelo `main.py`, para o movimento coordenado. Representa um armazém: o robô fica no chão, em frente a uma estante de três prateleiras com uma caixa em cada uma. A caixa azul, na prateleira do meio, é o alvo do movimento: o braço sai de uma pose recolhida e se aproxima dela. As outras duas caixas servem de obstáculos, para mostrar que o braço passa sem tocar em nada.

### `limits_scene.xml` — pedestal

Usada pelo `limits_demo.py`, para mostrar os limites de cada junta. É uma cena mais simples, sem estante nem caixas: o robô fica sobre um pedestal fixo, acima do chão. O pedestal existe porque, no chão, a `joint_2` bateria nele antes de chegar ao seu limite, e a demonstração não mostraria a faixa real da junta. Assim, cada junta percorre toda a sua faixa sem encostar em nada.

### `scene.xml` — cena original do Menagerie

Só chão, céu e luz, com o robô sozinho. É usada pelo `smoke_test.py` para testar a instalação e é reaproveitada pela `shelf_scene.xml`.

## Como executar

Requisitos: Python 3 (o projeto foi desenvolvido com Python 3.14, no Windows 11).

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
python -m tests.fkine_validation
```

Compara a `fkine` (DH clássico, em `kinematics/fkine.py`) com a pose do `pinch_site` no MuJoCo em 27 configurações (home, cada junta em cada limite e 10 aleatórias). Imprime a tabela de erros e salva `figures/fkine_validation.csv`.

### 9. Validar a jacobiana (Parte C1)

```bash
python -m tests.jacobian_validation
```

Compara a jacobiana geométrica com diferenças finitas da `fkine` (critério: diferença < 10⁻⁵) e com a do MuJoCo.

### 10. Testar a cinemática inversa (Parte B)

```bash
python -m tests.ikine_roundtrip
```

Roda o teste de ida e volta com 200 configurações (≈ 10 s), imprime a taxa de sucesso, os erros máximos e a média de iterações, e salva `figures/ikine_roundtrip.csv`. No fim, mostra que alvos sem solução dão `ok = False`.

### 11. Ver as múltiplas soluções da cinemática inversa (Parte B)

```bash
python src/ik_solutions_demo.py
```

Calcula 4 soluções para a mesma pose da ferramenta e leva o robô por elas na cena da estante (≈ 30 s). Entre uma solução e outra, a mão sai do alvo e volta, porque o movimento é interpolado no espaço das juntas. Em cada solução, mostra na tela a distância da ferramenta ao alvo: ≈ 4 mm, porque os atuadores de posição não compensam a gravidade e o braço afunda um pouco (sem gravidade, cai para ≈ 0,3 mm).

## Uso de IA

### Ferramentas e para quê

Foi utilizado o **Claude Code** (modelo Claude Sonnet 5.5) durante todo o projeto, para:

- explicar como o MuJoCo funciona (`MjModel` e `MjData`, `qpos`/`ctrl`, atuadores de posição) e como é a estrutura do MJCF antes de escrever código;
- montar o ambiente e escrever os arquivos de cena e os scripts, sempre em passos curtos e com explicação de cada trecho;
- criar scripts de verificação, sem janela, que medem contatos e folga entre o robô e a cena.

A pose final do movimento coordenado **não** foi calculada pela IA: ela foi encontrada manualmente, movendo os sliders do visualizador, e a IA apenas verificou o resultado (a mão para a 11,1 cm da face da caixa, com a ferramenta horizontal).

### Um exemplo em que a IA ajudou de verdade

Ao testar a sequência de movimentos, a `joint_1` não girava. A IA escreveu os scripts `helpers/sweep_joints.py`, que mede o erro de acompanhamento de cada junta e expôs a `joint_1` presa, e `helpers/j1_diag.py`, que lê os contatos a cada passo da simulação. Com eles, descobriu que `base_link` e `shoulder_link` estavam em contato permanente, com uma força da ordem de 1,8 × 10⁶ N. A causa era uma sobreposição de 1,2 cm entre as malhas de colisão do próprio modelo do Menagerie, e não um erro no código do projeto. A correção foi excluir esse par de contato nas duas cenas. Sem a ferramenta, o problema provavelmente seria procurado por muito tempo no lugar errado.

Esses scripts foram rodados em um estágio mais inicial do projeto, em que a pose inicial era outra (`HOME`). Como as cenas atuais já têm a exclusão de contato, hoje eles não reproduzem mais o travamento; a seção sobre `helpers/` explica como reproduzi-lo.

### Um exemplo em que a IA errou

Ao decidir como organizar os arquivos do robô, a IA afirmou que copiar o modelo para a pasta da cena permitiria um `<include>` simples entre as cenas, sem ter testado. Ao executar, o carregamento falhou: o `<include>` entre pastas diferentes quebra o caminho das malhas (`meshdir`). O erro foi percebido porque o programa falhou ao rodar, e a solução foi achatar as pastas em `scene/`. A lição foi que uma afirmação da IA sobre o comportamento de uma ferramenta precisa ser testada antes de ser aceita.