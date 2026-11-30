# Kinova Gen3 no MuJoCo

## Índice

- [Overview](#overview)
- [Estrutura de pastas](#estrutura-de-pastas)
- [Cenas](#cenas)
- [Figuras](#figuras)
- [Como executar](#como-executar)
  - [Instalação](#instalação)
  - [Primeira etapa](#primeira-etapa)
  - [Parte A: cinemática direta](#parte-a-cinemática-direta)
  - [Parte B: cinemática inversa](#parte-b-cinemática-inversa)
  - [Parte C: cinemática diferencial](#parte-c-cinemática-diferencial)
  - [Parte D: cenários com controle de velocidade](#parte-d-cenários-com-controle-de-velocidade)
- [Uso de IA](#uso-de-ia)
- Outros documentos: [relatório (PDF)](REPORT.pdf), [relatório (Markdown)](REPORT.md) e [diário de IA](IA.md)

## Overview

Este projeto foi feito na disciplina de Robótica (ECOM062) do curso de Engenharia de Computação da UFAL. O simulador é o **MuJoCo** (versão 3.17.0), e o robô é o **Kinova Gen3**, um manipulador de 7 graus de liberdade, com modelo do *MuJoCo Menagerie*. O cenário é um armazém: o robô fica diante de uma estante de três prateleiras com caixas, e a caixa azul da prateleira do meio é o alvo.

O projeto tem duas etapas:

**1. Simulação física (Projeto 1).** Colocar o robô para funcionar no simulador:
1. **Cenário coerente** com o uso do robô, com objetos além do chão (a estante com as caixas).
2. **Mover cada junta individualmente por código**, mostrando a sua faixa de movimento.
3. **Fazer pelo menos um movimento coordenado** que faça sentido no cenário: o braço sai de uma pose recolhida e estende a mão até perto da caixa azul.
4. **Declarar o uso de IA.**

**2. Cinemática e controle de velocidade (avaliação final).** Modelar a cinemática do mesmo robô e comandar as juntas por velocidade:
- **Parte A:** cinemática direta por DH, validada contra o simulador.
- **Parte B:** cinemática inversa numérica (DLS), com múltiplas soluções, tratamento de pose inalcançável e de limite de junta, e teste de ida e volta.
- **Parte C:** jacobiana, singularidades, manipulabilidade, mapa de `w` e elipsoides.
- **Parte D:** três cenários com as juntas comandadas em velocidade por *resolved-rate*.

Os métodos, os resultados e a discussão estão no **[relatório](REPORT.pdf)** (também em [Markdown](REPORT.md)), e o uso de IA nesta etapa está no **[diário de IA](IA.md)**.

## Estrutura de pastas

```
kinova-gen3-picking-simulation/
├── README.md, REPORT.pdf, REPORT.md, IA.md, requirements.txt
├── kinematics/   cinemática: fkine (DH), ikine (DLS), jacobiana, manipulabilidade e limites das juntas
├── tests/        validações: FK × MuJoCo, jacobiana × diferenças finitas, ida e volta da IK
├── analysis/     singularidades, mapa de w e elipsoides
├── scenarios/    controlador resolved-rate e os cenários 1 a 3 da Parte D
├── simulation/   modelo do Menagerie, cenas e o modelo com atuadores de velocidade
├── src/          demos no simulador: 1ª etapa, múltiplas soluções da IK e singularidade
├── helpers/      diagnósticos da 1ª etapa (o travamento da joint_1)
└── figures/      figuras e dados (CSV) gerados pelos scripts
```

## Cenas

As cenas ficam em `simulation/`. Na Parte D, elas são carregadas com atuadores de velocidade e compensação de gravidade (`simulation/velocity_model.py`), sem alterar os arquivos.

- **`shelf_scene.xml`** (armazém): o robô no chão, diante da estante com as três caixas. Usada pelo movimento coordenado, pelas múltiplas soluções da IK e pelos cenários 1 e 3.
- **`limits_scene.xml`** (pedestal): o robô sobre um pedestal, com espaço livre em volta. Usada pelos limites das juntas, pela singularidade e pelo cenário 2.
- **`scene.xml`** (original do Menagerie): só chão, céu e luz. Usada pelo teste de instalação e pelas validações.

As duas cenas próprias excluem o contato entre `base_link` e `shoulder_link`: as malhas de colisão desses elos se sobrepõem 1,2 cm no modelo original e travam a `joint_1`.

## Figuras

As figuras completas ficam em `figures/`, junto com os dados (CSV) de onde foram geradas. O relatório usa versões compactas das figuras dos cenários.

| Figura | O que mostra |
|---|---|
| [`w_map.png`](figures/w_map.png) | Mapa de `w` sobre `joint_4` × `joint_6`, com as singularidades marcadas. |
| [`ellipsoids.png`](figures/ellipsoids.png) | Elipsoides de velocidade em três configurações: bem condicionada, intermediária e perto da singularidade. |
| [`scenario1.png`](figures/scenario1.png) | Cenário 1: reta com perfil trapezoidal. |
| [`scenario2.png`](figures/scenario2.png) | Cenário 2: passagem pela singularidade, pseudoinversa × DLS, com o detalhe de 50 ms. |
| [`scenario3.png`](figures/scenario3.png) | Cenário 3: mão parada, sem e com o movimento no espaço nulo. |

Tabelas: [`fkine_validation.csv`](figures/fkine_validation.csv) (Parte A), [`ikine_roundtrip.csv`](figures/ikine_roundtrip.csv) (Parte B) e [`singularities.csv`](figures/singularities.csv) (Parte C).

## Como executar

Requisitos: Python 3 (o projeto foi desenvolvido com Python 3.14, no Windows 11).

Todos os comandos são rodados **a partir da raiz do repositório** (a pasta `kinova-gen3-picking-simulation/` criada pelo `git clone`), com o ambiente virtual ativado.

### Instalação

```bash
git clone https://github.com/KauaLessa/kinova-gen3-picking-simulation.git
cd kinova-gen3-picking-simulation
python -m venv .venv
.venv\Scripts\Activate.ps1          # Windows (PowerShell); no cmd: .venv\Scripts\activate.bat
                                    # Linux e macOS: source .venv/bin/activate
pip install -r requirements.txt     # mujoco 3.17.0, numpy 2.5.4, matplotlib 3.11.2
python src/smoke_test.py            # opcional: carrega o robô e lista as 7 juntas
```

### Primeira etapa

```bash
python src/limits_demo.py       # cada junta até os seus limites, no pedestal
python src/main.py              # movimento coordenado até a caixa azul
```

### Parte A: cinemática direta

```bash
python tests/fkine_validation.py    # FK × MuJoCo em 27 configurações; salva figures/fkine_validation.csv
```

### Parte B: cinemática inversa

```bash
python tests/ikine_roundtrip.py     # ida e volta com 200 configurações (≈ 10 s); salva figures/ikine_roundtrip.csv
python src/ik_solutions_demo.py     # 4 soluções para a mesma pose, no simulador (≈ 30 s)
```

### Parte C: cinemática diferencial

```bash
python tests/jacobian_validation.py     # jacobiana × diferenças finitas
python analysis/singularities.py        # tabela das singularidades; salva figures/singularities.csv
python src/singularity_demo.py          # o braço estica até a singularidade, com w e a direção perdida na tela
python analysis/manipulability_map.py   # salva figures/w_map.png (≈ 10 s)
python analysis/ellipsoids.py           # salva figures/ellipsoids.png
```

### Parte D: cenários com controle de velocidade

```bash
python scenarios/scenario1_line.py
python scenarios/scenario2_singularity.py
python scenarios/scenario3_nullspace.py
```

Cada cenário espera 5 s antes de começar (para enquadrar a cena), mostra na tela as medidas ao vivo e, no fim, salva o CSV e a figura em `figures/`. Com `--no-viewer`, roda sem janela e só salva os arquivos.

## Uso de IA

Foi utilizado o **Claude Code** durante todo o projeto: com o modelo Claude Sonnet 5.5 até 2026-10-29, e com o Claude Opus 5.5 a partir de 2026-10-30 (incluindo toda a avaliação final).

**Avaliação final:** o uso está registrado no **[diário de IA](IA.md)**, com os episódios em que a saída da IA estava errada ou inadequada e foi corrigida pelo aluno, a evidência (o prompt, a resposta, o diff), os erros da IA pegos por testes e o que a IA sozinha não fez.

**Primeira etapa:** a IA explicou o funcionamento do MuJoCo e do MJCF, escreveu as cenas e os scripts em passos curtos e criou verificações sem janela (contatos e folga). A pose final do movimento coordenado foi encontrada à mão, nos sliders do visualizador.
- **Um exemplo em que ajudou:** a `joint_1` não girava. Os scripts de `helpers/` mostraram um contato permanente de ≈ 1,8 × 10⁶ N entre `base_link` e `shoulder_link`, causado por uma sobreposição das malhas do próprio modelo do Menagerie; a correção foi excluir esse contato nas cenas. Para reproduzir o problema, basta remover o `<exclude>` de `simulation/shelf_scene.xml` e rodar `python helpers/j1_diag.py`.
- **Um exemplo em que errou:** a IA afirmou, sem testar, que um `<include>` entre pastas diferentes funcionaria. Ao rodar, o caminho das malhas (`meshdir`) quebrou, e a solução foi achatar as pastas do modelo. A lição foi testar antes de aceitar uma afirmação da IA.
