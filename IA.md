# Diário de IA

Registro do uso de IA na avaliação final (cinemática e controle de velocidade). O uso na primeira etapa está na seção "Uso de IA" do `README.md`.

- **Ferramenta:** Claude Code, no terminal.
- **Modelo:** Claude Opus 5.5 (a partir de 2026-10-30; antes, Claude Sonnet 5.5).
- **Forma de trabalho:** cada passo foi planejado com a IA antes de qualquer código. O plano trazia os arquivos que mudariam e como a mudança seria validada. Nenhum arquivo foi alterado sem confirmação, e cada afirmação sobre o MuJoCo ou o modelo precisava ser testada antes de ser aceita.

---

## Episódios de intervenção

Situações em que a saída da IA estava errada, incompleta ou inadequada e só foi resolvida pela análise do aluno.

### 1. Cinemática inversa: a "melhor tentativa" somava metros com radianos

| Campo | Registro |
|---|---|
| Data | 2026-11-29, Parte B (passo B2) |
| Objetivo | Implementar `ikine` por DLS, com recomeços, devolvendo a melhor tentativa quando não converge |
| Pedido (resumo) | "Pode seguir para o B2." (o plano aprovado: DLS, limites, teste de alcance e recomeços) |
| O que veio | `kinematics/ikine.py` funcionando. Para escolher a melhor tentativa entre os recomeços, o código usava a norma do vetor de erro `[e_posição (m); e_orientação (rad)]`, ou seja, somava metros com radianos. A própria IA apontou isso como uma "ressalva", mas manteve a solução, dizendo que ela "só serve para escolher a melhor tentativa". |
| Estava correto? | **Parcialmente.** O sucesso (`ok`) era decidido com as tolerâncias separadas, mas a escolha da melhor tentativa dependia de uma soma sem significado físico: 1 rad valia o mesmo que 1 m. |
| Intervenção | O aluno não aceitou a ressalva: "Acho que precisamos de um erro mais objetivo. Talvez misturar duas grandezas não seja o ideal. Existe alguma alternativa?" A IA propôs três opções; o aluno aprovou a medida adimensional `score = max(‖e_p‖/TOL_POS, ‖e_o‖/TOL_ROT)` ("quantas tolerâncias longe do alvo"). Com ela, a convergência passou a ser `score < 1`, e uma só regra decide o sucesso e escolhe a melhor tentativa. |
| Como verificaram | Comparação das duas medidas nas 10 tentativas de um alvo inalcançável (a 0,92 m do ombro); repetição dos testes à mão do B2, com resultados idênticos; e, depois, o teste de ida e volta com 200 casos (200 de 200, com 0 casos marcados `ok` fora da tolerância). |

**Evidência: a comparação feita na hora** (alvo a 0,92 m do ombro, inalcançável; trecho):

| Tentativa | Erro de posição | Erro de orientação | Soma misturada (antes) | `score` (depois) |
|---|---|---|---|---|
| 0 | 218,0 mm | 10,5° | 0,285 | 21 802 |
| 4 | 199,1 mm | 11,1° | 0,277 | 19 915 |
| 6 | 291,1 mm | 5,2° | 0,305 | 29 111 |

**Evidência: o diff** (`kinematics/ikine.py`, da versão com a soma para a versão com o `score`):

```diff
-def converged(e):
-    return np.linalg.norm(e[:3]) < TOL_POS and np.linalg.norm(e[3:]) < TOL_ROT
+def score(e):
+    """How many tolerances the pose is from the target, in the worse of position and orientation.
+
+    Each error is divided by its own tolerance, so meters and radians are never added together.
+    score < 1 means both errors are inside their tolerances.
+    """
+    return max(np.linalg.norm(e[:3]) / TOL_POS, np.linalg.norm(e[3:]) / TOL_ROT)
 ...
-        err = np.linalg.norm(pose_error(T_d, fkine(q)))
-        if err < best_err:
-            best_q, best_err = q, err
+        s = score(pose_error(T_d, fkine(q)))
+        if s < best_score:
+            best_q, best_score = q, s
```

### 2. Os scripts só rodavam com `python -m`

| Campo | Registro |
|---|---|
| Data | 2026-11-30, depois da Parte D |
| Objetivo | Rodar os cenários de controle de velocidade |
| Pedido (resumo) | O aluno rodou `python3 scenarios/scenario1_line.py` |
| O que veio | Os scripts de `tests/`, `analysis/` e `scenarios/` tinham sido projetados pela IA para rodar só como módulo (`python -m scenarios.scenario1_line`). Rodando como arquivo, falhavam: `ModuleNotFoundError: No module named 'kinematics'`. |
| Estava correto? | **Não (inadequado).** O README mostrava a forma certa, mas o projeto quebrava na forma mais comum de rodar um script. Isso pesa no critério "o código roda seguindo o README". |
| Intervenção | O aluno trouxe o erro. A IA explicou a causa (rodando como arquivo, o Python põe no caminho a pasta do script, e não a raiz) e ofereceu duas saídas. O aluno escolheu que as duas formas funcionassem: "pode fazer a mudança nos 9 arquivos". |
| Como verificaram | Os 9 scripts rodados como arquivo, todos terminando sem erro; o `-m` continuou funcionando; e os arquivos de `figures/` regenerados ficaram idênticos (`git diff` vazio). |

**Evidência: o erro original:**

```
python3 scenarios/scenario1_line.py
Traceback (most recent call last):
  File "C:\dev\bot_workspace\kinova-gen3-picking\scenarios\scenario1_line.py", line 19, in <module>
    from kinematics.fkine import fkine
ModuleNotFoundError: No module named 'kinematics'
```

**Evidência: o diff** (o mesmo padrão nos 9 arquivos; exemplo de `tests/fkine_validation.py`, commits `674a6d6` → `3f3dbd2`):

```diff
 import csv
+import sys
 from pathlib import Path
 ...
-from kinematics.fkine import fkine
-
 ROOT = Path(__file__).resolve().parents[1]
+sys.path.insert(0, str(ROOT))  # project root, so that kinematics/ etc. are found when run as a file
+from kinematics.fkine import fkine  # noqa: E402
```

### 3. Os cenários não serviam para gravar o vídeo

| Campo | Registro |
|---|---|
| Data | 2026-11-30, depois da Parte D |
| Objetivo | Rodar os três cenários com o visualizador, para o vídeo |
| Pedido (resumo) | O aluno assistiu aos cenários e perguntou: "No cenário scenario2_singularity, o robô executa duas vezes a mesma posição (inicial -> esticado -> inicial -> esticado). É isso mesmo?" e "No cenário 1, o robô inicia o movimento imediatamente. Dessa forma, fica difícil ajustar a cena para enquadrar o robô antes que o movimento comece". |
| O que veio | Cenários corretos no cálculo, mas: (a) o movimento começava no instante em que a janela abria; (b) nos cenários 2 e 3, duas execuções (pseudoinversa e DLS; sem e com o espaço nulo) apareciam sem nada na tela que as distinguisse. Para quem assiste ao vídeo, o cenário 2 parecia "o mesmo movimento duas vezes", e o 3 começava com 8 s de robô parado sem explicação. |
| Estava correto? | **Parcialmente.** Os números e as figuras estavam certos, mas a saída não servia para o uso pedido (o vídeo ao lado dos gráficos). |
| Intervenção | O aluno pediu o texto na tela e a espera antes do movimento. Foram acrescentados: uma contagem regressiva de 5 s antes de cada cenário (2 s entre execuções); o nome da execução e, ao vivo, o tempo, `w`, σ_min, o erro e a velocidade da ferramenta no canto da tela. |
| Como verificaram | Um viewer falso registrou os textos ("pseudoinverse \| 5 s" na contagem; "straight line (pinv) \| 0.50 s \| 0.0380 \| 0.1479 \| 0.6 mm \| 0.100 m/s" durante o movimento); os resultados numéricos ficaram iguais; e o aluno assistiu aos três cenários com a janela. |
| Efeito colateral encontrado | Com a espera, a trajetória começaria "adiantada" em 5 s, porque usava o tempo absoluto da simulação. A IA corrigiu isso junto: a referência passou a usar o tempo desde o início do movimento. |

---

## Verificações feitas pelo aluno (sem erro da IA, mas com efeito no projeto)

| Data | Pergunta do aluno | O que se fez |
|---|---|---|
| 2026-11-30 | "Com relação ao cálculo do W, é possível utilizar mais casas decimais, ou o numpy, para evitar que o determinante saia negativo? [...] afetaria a análise?" | A IA testou em vez de responder de memória: o `det(JJᵀ)` só sai negativo exatamente na singularidade (490 de 1000 configurações singulares), como ruído de ≈ 10⁻¹⁹; `np.longdouble` é igual ao float64 no Windows; e mais precisão não mudaria a análise. O aluno escolheu calcular `w` pelo produto dos valores singulares. |
| 2026-11-30 | "O que é essa fórmula q̇ = J†(ẋ_d + K·e)? Ela aparece em specs.md? Dá onde ela veio?" | A IA mostrou onde ela está no `specs.md` (linhas 17 e 47) e a deduziu: de `ẋ = J·q̇` à malha fechada `ė = −K·e`, com a origem na literatura (Whitney, 1969; Siciliano, cap. 3). |
| 2026-11-30 | "No scenario1_line [...] a ferramenta deveria se mover? Ela está se deslocando horizontalmente em relação à estante." | A IA confirmou com o `specs.md` (cenário 1: reta com perfil de velocidade, orientação mantida) e disse que a direção lateral foi escolha dela, não do `specs.md`. O aluno decidiu manter a reta lateral. |

---

## Erros da IA pegos por testes

Afirmações ou escolhas da IA que se mostraram erradas quando testadas. Não são intervenções do aluno, mas mostram por que nenhuma afirmação foi aceita sem teste.

| Parte | O que a IA afirmou ou escolheu | O que o teste mostrou |
|---|---|---|
| A | No planejamento, a IA escreveu que "o DH termina na interface (o fim do braço), e o `pinch_site` do MuJoCo fica mais à frente. Será preciso comparar com o referencial equivalente ou acrescentar uma transformação fixa." | O último referencial do DH **coincide** com o `pinch_site`. A tabela do fabricante, sem nenhum ajuste, bate com ele: 27 de 27 configurações com erro de até 0,46 mm e 0°. |
| C | A IA listou `joint_6 = 0`, `joint_4 = 0` e `joint_2 = 0` como singularidades candidatas. | `joint_6 = 0` ou `joint_2 = 0` sozinhos **não** são singulares (posto 6 em 500 de 500 configurações): a sétima junta compensa. A singularidade interna exige `joint_2 = joint_6 = 0` juntas, mais `joint_3` ou `joint_5` em 0. |
| B | O plano do B4 esperava a ferramenta a menos de 1 mm do alvo no simulador. | Deu ≈ 4 mm. O teste com a gravidade desligada (0,3 mm) mostrou que a causa era o braço afundando: os atuadores de posição da primeira etapa não compensam a gravidade. |
| D | A primeira trajetória do cenário 2 era uma reta lateral tangente ao alcance máximo. | As pontas da reta ficavam fora do alcance, e a IK do ponto inicial falhou (`ok = False`). Foi trocada por uma reta radial. |
| D | O ponto inicial do cenário 2 vinha de um chute da IK que levava ao cotovelo para baixo. | A `joint_2` começava em 128°, colada no limite (129°); na volta, ela parava no limite, e o erro ficava em 11,7 mm. Trocado pelo cotovelo para cima (81° de folga). |
| D | O laço de controle lia a posição da ferramenta logo depois do `mj_step`. | O MuJoCo deixa nesse momento a posição do passo anterior: ≈ 0,2 mm de erro falso a 0,1 m/s. Corrigido com `mj_forward` no início de cada ciclo. |
| D | O laço com o visualizador dormia um passo inteiro (`sleep(timestep)`) a cada ciclo. | Somado ao tempo de cálculo, a simulação ficava ≈ 2× mais lenta que o relógio. Corrigido: dorme só o que falta. Os três cenários passaram a rodar a 2,00 s de relógio para 2,0 s simulados. |

---

## O que a IA sozinha não fez

- **Decidir o que é aceitável.** A IA chegou a sinalizar a soma de metros com radianos (episódio 1), mas a manteve; foi o aluno quem decidiu que o critério precisava ser objetivo.
- **Usar o resultado de verdade.** Os problemas dos episódios 2 e 3 só apareceram quando o aluno rodou os scripts do jeito comum e tentou gravar a tela. Todos os testes da IA passavam, porque rodavam com `-m` e sem janela.
- **Escolher o cenário do aluno e o mapa de `w`.** A IA testou e recomendou opções, mas a escolha foi do aluno: o espaço nulo para maximizar `w` diante da caixa azul; o mapa em `q4 × q6` com `q2 = 0`; e a pasta `analysis/`.
- **Acertar de primeira sem testar.** Todos os erros da tabela anterior eram afirmações plausíveis que só caíram quando foram testadas.
