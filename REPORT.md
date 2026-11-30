# Relatório: cinemática e controle de velocidade do Kinova Gen3

**Robô:** Kinova Gen3, 7 juntas de revolução, com punho esférico (modelo do MuJoCo Menagerie).
**Simulador:** MuJoCo 3.17.0.
**Aplicação (Projeto 1):** um armazém. O robô fica diante de uma estante de três prateleiras com caixas, e a caixa azul da prateleira do meio é o alvo.
**Ferramenta:** o `pinch_site` do modelo.

Todos os números abaixo são gerados pelos scripts do repositório (ver "Como executar" no `README.md`). Os dados ficam em `figures/`.

---

## A. Cinemática direta

**Convenção: DH clássico**, `Aᵢ = Rz(θᵢ)·Tz(dᵢ)·Tx(aᵢ)·Rx(αᵢ)`, com a tabela do fabricante (User Guide Gen3 R07, tabela 94). Todos os `aᵢ` são 0.

| i | αᵢ | dᵢ (m) | θᵢ |
|---|---|---|---|
| 0 (base) | π | 0 | 0 |
| 1 | π/2 | −(0,1564 + 0,1284) | q1 |
| 2 | π/2 | −(0,0054 + 0,0064) | q2 + π |
| 3 | π/2 | −(0,2104 + 0,2104) | q3 + π |
| 4 | π/2 | −(0,0064 + 0,0064) | q4 + π |
| 5 | π/2 | −(0,2084 + 0,1059) | q5 + π |
| 6 | π/2 | 0 | q6 + π |
| 7 | π | −(0,1059 + 0,0615) | q7 + π |

**Conferência à mão na pose zero:**
- z = 0,1564 + 0,1284 + 2·0,2104 + 0,2084 + 2·0,1059 + 0,0615 = **1,1873 m**;
- y = −(0,0054 + 3·0,0064) = **−0,0246 m**.

A `fkine` dá exatamente esses valores, e o MuJoCo dá z = 1,1874 m e y = −0,0249 m.

**Validação contra o simulador** (`tests/fkine_validation.py`): 27 configurações. São 3 poses "home" (a pose zero, `REST` e `APPROACH`), cada junta em cada limite (14) e 10 aleatórias. A pose do simulador é a do `pinch_site` depois de `mj_forward`.

| Medida | Resultado | Critério |
|---|---|---|
| Erro de posição máximo | **0,462 mm** | < 1 mm |
| Erro de orientação máximo (ângulo de `R_calcᵀ R_sim`) | **0,0000°** | < 0,5° |
| Configurações dentro do critério | **27 de 27** | |

- **Nenhum ajuste foi necessário:** offsets, sentidos de rotação e o fim da cadeia batem, e o último referencial do DH coincide com o `pinch_site`.
- **O resíduo de 0,26 a 0,46 mm** vem da folha de dados, que arredonda as medidas a 0,1 mm (0,1564 contra 0,15643 no modelo), e de um deslocamento de 0,175 mm do punho que o DH não tem.
- **A orientação dá exatamente 0°** porque só os comprimentos diferem; os eixos são os mesmos.

## B. Cinemática inversa

**Método: numérico, por DLS** (`kinematics/ikine.py`). O braço tem 7 juntas para 6 coordenadas da pose, então não há uma solução fechada única.

A cada iteração:
- **Erro da pose:** `e = [p_d − p; e_o]`, com `e_o = ½ Σ rᵢ × r_dᵢ` (Siciliano).
- **Passo:** `Δq = Jᵀ(JJᵀ + λ²I)⁻¹ e`, com λ = 0,05.
- **Limites:** as juntas 2, 4 e 6 são cortadas nos limites, e as contínuas são levadas a [−π, π).
- **Parada:** convergiu quando `score = max(‖e_p‖/0,01 mm; ‖e_o‖/10⁻⁴ rad) < 1`.
- **Recomeços:** se não convergir em 300 iterações, recomeça de até 9 chutes aleatórios.

**Tratamento de erros:** `ikine` devolve sempre `(q, ok, iterações)` e nunca devolve "lixo em silêncio".
- **Alvo fora do alcance:** um teste geométrico (a distância ao ombro é maior que a soma dos comprimentos) devolve `ok = False` sem iterar.
- **Sem solução dentro dos limites:** `ok = False`, e `q` é só a melhor tentativa.

**Teste de ida e volta** (`tests/ikine_roundtrip.py`): N = 200 configurações aleatórias dentro dos limites, com chute zero. O teste compara as **poses** `fkine(ikine(T_i))` e `T_i`, e não os ângulos: o braço é redundante, e outro `q` com a mesma pose também está certo.

| Medida | Resultado |
|---|---|
| Sucesso de primeira | 195 de 200 (as falhas são juntas presas no limite) |
| Sucesso com recomeços | **200 de 200** |
| Média de iterações | 44,2 |
| Erro máximo | 0,0100 mm e 0,0034° |
| Casos `ok` fora da tolerância (verificado de forma independente) | 0 |

**Casos sem solução** (todos devem dar `ok = False`):

| Alvo | Resultado |
|---|---|
| A 1,5 m | `ok = False`, 0 iterações |
| A 0,92 m do ombro | `ok = False`, depois dos recomeços |
| A pose de `q4 = 2,8 rad` (o limite é 2,57) | `ok = False`. A melhor tentativa fica a 65 mm, com a `joint_4` no limite. |

**Múltiplas soluções** (`src/ik_solutions_demo.py`, na estante): a mesma pose da `APPROACH` (diante da caixa azul) tem infinitas soluções. O código escolhe **a mais próxima do chute inicial**; na prática, passa-se a pose atual, para o robô não "pular" de configuração. Quatro delas, todas sem contato com a estante:

| Solução | q1 | q3 | q5 | q6 | q7 |
|---|---|---|---|---|---|
| `APPROACH` | 0° | 0° | 0° | −40,9° | 0° |
| Cotovelo à esquerda | −29,3° | +37,4° | +9,6° | −42,7° | −18,1° |
| Cotovelo à direita | +27,4° | −34,4° | −8,4° | −41,0° | +16,6° |
| Punho invertido | 0° | 0° | −180° | +40,9° | −180° |

As soluções "cotovelo" são o auto-movimento do braço redundante. O punho invertido é uma solução discreta e exata: q5 + π, −q6, q7 + π.

## C. Cinemática diferencial

**Jacobiana geométrica, 6×7, no referencial da base**, para o `pinch_site` (`kinematics/jacobian.py`).
- **As linhas:** 0 a 2 dão a velocidade linear (m/s); 3 a 5, a angular (rad/s).
- **A coluna i:** `[zᵢ₋₁ × (p − oᵢ₋₁); zᵢ₋₁]`.
- **Validação** (`tests/jacobian_validation.py`, 13 configurações):
  - contra as diferenças finitas centrais de `fkine`, a diferença máxima é de **2,8 × 10⁻¹⁰** (o critério era 10⁻⁵);
  - contra o `mj_jacSite` do MuJoCo, é de 3,5 × 10⁻⁴ (o mesmo arredondamento do DH).

**Singularidades** (`analysis/singularities.py`), pela SVD de J, com o posto contado com σ > 10⁻⁹:

| Configuração | Posto | Classe | O que "some" |
|---|---|---|---|
| `q4 = 0` (braço esticado; exato com `q3 = 0`) | 5 | **de fronteira** | a velocidade ao longo do braço, para fora (0,0° da linha ombro-punho): a ferramenta não consegue se afastar mais do ombro |
| `q2 = q6 = 0` (eixos 1-3 e 5-7 alinhados; exato com `q3` ou `q5` em 0) | 5 | **interna** | um movimento lateral (y) combinado com uma rotação |
| `q4 = q6 = 0` e a pose zero | 4 e 3 | de fronteira, degeneradas | várias direções |

Dois resultados importantes:
- **Um alinhamento sozinho não basta.** `q6 = 0` ou `q2 = 0` sozinhos dão posto 6 em 500 de 500 configurações aleatórias, porque a sétima junta compensa. Num braço de 6 juntas, cada um deles seria singular.
- **As singularidades exatas pedem uma condição extra.** Sem ela, σ_min fica pequeno (mediana de 0,002 para `q4 = 0`) mas não zero. O motivo são os deslocamentos laterais de 1,18 e 1,28 cm do DH: zerando-os num teste, `q4 = 0` sozinho e `q2 = q6 = 0` sozinhos viram singularidades exatas.

**No simulador** (`src/singularity_demo.py`): o braço estica na horizontal sobre o pedestal. A tela mostra `w`, σ_min e κ, e uma seta na direção linear de menor σ. `w` cai de 0,107 para ≈ 2 × 10⁻⁶ (10⁻¹⁶ sem gravidade), e a seta aponta ao longo do braço.

**Medidas de manipulabilidade** (`kinematics/manipulability.py`):
- **`w = σ₁·…·σ₆`:** igual a `√det(JJᵀ)`, mas sem NaN. Na singularidade, o det sai como ruído de ≈ 10⁻¹⁹, negativo em ≈ metade dos casos.
- **κ = σ_max/σ_min** e **σ_min**.

![Mapa de w](figures/w_map.png)

**Mapa de `w`** sobre `q4 × q6`, com as outras juntas em 0:
- as duas singularidades aparecem como as linhas tracejadas, onde `w` ≈ 0;
- o máximo, 0,059, fica com o cotovelo e o punho dobrados em ângulo reto (q4, q6 = ±90°).

![Elipsoides](figures/ellipsoids.png)

**Elipsoides de velocidade linear** (os semieixos são os σ de `J_v`):

| Configuração | σ (m/rad) | κ (de J) |
|---|---|---|
| Bem condicionada (`APPROACH`) | 0,69, 0,68 e 0,28 | 12,5 |
| Intermediária | 0,98, 0,58 e 0,13 | 17,3 |
| Perto da singularidade (braço e punho quase esticados) | 1,04, 0,27 e **0,016** | 272 |

No terceiro caso, o elipsoide vira um disco perpendicular ao braço.

## D. Cenários com controle de velocidade

**Modo de velocidade** (`simulation/velocity_model.py`):
- **Os atuadores:** a cena é lida com `MjSpec`, e cada atuador de posição vira um atuador `velocity`, com torque = `kv·(q̇_cmd − q̇)` (kv = 100 nas juntas 1 a 4 e 50 nas juntas 5 a 7).
- **O `ctrlrange`:** os limites de velocidade da folha de dados (1,39 e 1,22 rad/s).
- **Compensação de gravidade nos elos:** sem ela, o braço afundava 231 mm em 3 s. A compensação é **ideal**, porque usa as massas exatas do modelo.

**Controlador** (`scenarios/controller.py`): `q̇ = J†(ẋ_d + K·e)`, com K = 5 s⁻¹, a 500 Hz. O `q` é medido no simulador a cada ciclo.

**O que o controlador faz nos limites:**
- **Velocidade:** o vetor `q̇` inteiro é **escalado** pelo mesmo fator. A direção da ferramenta se mantém; ela só fica mais lenta.
- **Posição:** uma junta a menos de 0,03 rad do limite, indo para fora, **para**.

Os limites aparecem tracejados nos gráficos.

| Cenário | Resultado (medido no simulador) |
|---|---|
| **1. Reta** de 30 cm em y, diante da estante, em trapézio (0,1 m/s; 0,2 m/s²), com orientação constante. Pseudoinversa. | Erro máximo de 0,59 mm e 0,03° (a orientação se mantém); ‖v‖ acompanha o trapézio (pico de 0,102 m/s); `q̇` ≤ 0,43 rad/s, sem saturação; `w` entre 0,038 e 0,061. |
| **2. A referência atravessa a fronteira:** a ferramenta vai em x até **10 mm além do alcance** e volta. Pseudoinversa × DLS, com λ² = 0,1²·(1 − (σ_min/0,05)²) quando σ_min < 0,05, e 0 fora disso. | **Pseudoinversa:** pede até 3,3 × 10⁵ rad/s, satura em 654 passos, e o comando de cada junta troca de sinal ≈ 370 vezes em 1,2 s; a velocidade **medida** chega a 2,31 rad/s (acima do limite) em 52 passos; erro máximo de 10,8 mm e **7,9°**. **DLS:** pede no máximo 4,05 rad/s, com `q̇` suave e dentro dos limites (no máximo 1 troca de sinal por junta no mesmo trecho); erro máximo de 30,5 mm e 0,12°. As duas voltam a 0,27 mm. |
| **3. Espaço nulo:** a mão fica parada na pré-pega diante da caixa azul, partindo de outra solução da IK (cotovelo girado), com `q̇ = J†(K·e) + (I − J†J)·k0·∇w`. | Com k0 = 20, `w` vai de **0,032 para 0,066** em 8 s, e uma junta gira 83°, com a mão a 0,34 mm do alvo. Com k0 = 0, nada se mexe. |

![Cenário 1](figures/scenario1.png)
![Cenário 2](figures/scenario2.png)
![Cenário 3](figures/scenario3.png)

**Discussão:**
- **Cenário 1:** a ferramenta faz uma reta simples, mas cada junta tem um `q̇(t)` diferente; é o `J†` que traduz a reta em velocidades de junta a cada 2 ms. O erro que sobra (≈ 0,3 mm) é o arredondamento do DH: o controlador usa o modelo, e o erro é medido no simulador.
- **Cenário 2:**
  - **A pseudoinversa** rastreia melhor em posição (10,8 contra 30,5 mm), mas, perto de σ_min = 0, o termo 1/σ_min explode. Os comandos trocam de sinal a cada passo de 2 ms (o detalhe ampliado no fim da figura), o robô real seria sacudido, e a ferramenta gira 7,9° na passagem (contra 0,12° com a DLS).
  - **A velocidade medida passou do limite** mesmo com o comando saturado. Isso foi observado, mas a causa não foi verificada; a hipótese é o acoplamento dinâmico entre as juntas 3, 5 e 7, quase alinhadas.
  - **A DLS** troca precisão por velocidades limitadas: longe da singularidade, λ = 0, e ela é igual à pseudoinversa; perto dela, a ferramenta "gruda" na pose esticada e sai com atraso (o pico de 30 mm na volta).
  - **Reprodutibilidade:** perto da singularidade, a pseudoinversa é sensível a diferenças mínimas no estado inicial (com a janela aberta, o pico medido foi de 2,16 rad/s); a DLS é reprodutível.
- **Cenário 3:**
  - **Por que exige controle de velocidade:** o termo do espaço nulo é uma velocidade de junta que não move a mão (`J·(I − J†J) = 0`); não há equivalente num comando de posição.
  - **O que revelou:** a redundância do Gen3 é útil na pega. Com a mão parada, o braço pode sair de uma configuração ruim e dobrar a sua manipulabilidade.
- **Mapa de `w` com as trajetórias:** a sobreposição não foi feita, porque o mapa fixa `q2 = 0` e as outras juntas em 0, e nenhum cenário passa por esse plano.

## Limitações

- **A compensação de gravidade é ideal**, com as massas exatas do modelo. No robô real, ela seria aproximada.
- **Os demos de `src/`** (as múltiplas soluções e a singularidade) usam os atuadores de posição da primeira etapa, sem compensação. Por isso o braço afunda ≈ 4 mm, e a distância ao alvo nesses demos é ≈ 4 mm, e não 0,3 mm.
- **Os limites de posição** usados são os do modelo (2,24, 2,57 e 2,09 rad), ≈ 0,01 rad mais conservadores que os da folha de dados.
