<h1 align="center">Pêndulo Invertido com ESP32</h1>

<p align="center"><b>Sistemas de Controle · Modelagem Dinâmica · Controle PID · Sistemas Embarcados</b></p>
<p align="center">Projeto acadêmico de Controle II — UFERSA, 2026</p>

<p align="center">
  <img src="https://img.shields.io/badge/ESP32-000000?style=flat-square&amp;logo=espressif&amp;logoColor=white" alt="ESP32"/>
  <img src="https://img.shields.io/badge/C%2B%2B-00599C?style=flat-square&amp;logo=cplusplus&amp;logoColor=white" alt="C++"/>
  <img src="https://img.shields.io/badge/Arduino-00979D?style=flat-square&amp;logo=arduino&amp;logoColor=white" alt="Arduino"/>
  <img src="https://img.shields.io/badge/MATLAB-CC5E24?style=flat-square" alt="MATLAB"/>
  <img src="https://img.shields.io/badge/Controle-PID-7952A3?style=flat-square" alt="PID"/>
</p>

## Sobre o projeto

Desenvolvimento de um sistema de controle para estabilização de um pêndulo invertido rotacional (tipo Furuta), utilizando ESP32 e controlador PID.

O objetivo é manter a haste em equilíbrio na posição vertical superior após seu posicionamento manual. A realimentação angular permite ao controlador comandar o movimento da base para corrigir os desvios em relação ao ponto de equilíbrio instável. O projeto concentra-se na estabilização próxima dessa posição, sem implementar a elevação automática da haste (swing-up).

O trabalho integra modelagem matemática, linearização, análise de estabilidade pelo lugar geométrico das raízes (LGR), simulação em MATLAB e implementação embarcada, com ensaios em bancada acadêmica.

<table align="center">
  <thead><tr><th>Etapa</th><th>Implementação</th></tr></thead>
  <tbody>
    <tr><td>Modelagem</td><td>Equação dinâmica linearizada e função de transferência</td></tr>
    <tr><td>Análise de estabilidade</td><td>Polos, zeros e lugar geométrico das raízes</td></tr>
    <tr><td>Controle</td><td>PID e compensação do movimento da base</td></tr>
    <tr><td>Instrumentação</td><td>Encoder incremental em quadratura</td></tr>
    <tr><td>Atuação</td><td>Motor de passo e geração temporizada de pulsos</td></tr>
    <tr><td>Avaliação</td><td>Simulação e verificação qualitativa em bancada</td></tr>
  </tbody>
</table>

## Arquitetura do sistema

<p align="center">
  <img src="assets/arquitetura_sistema.png" width="800" alt="Fluxo funcional: encoder, ESP32, driver A4988, bancada e realimentação angular"/>
</p>

O encoder mede a posição angular da haste. O ESP32 estima a velocidade angular e calcula o esforço de controle a partir do erro em relação à posição vertical superior. Esse esforço é convertido em uma referência de aceleração do motor, integrada para gerar a velocidade de comando e os pulsos de passo. O movimento da base busca compensar os desvios da haste, fechando a malha de realimentação angular.

## Protótipo

<p align="center">
  <img src="assets/galeria_prototipo.jpg" width="800" alt="Fotografias da montagem de bancada, motor de passo, encoder e driver"/>
</p>

<p align="center"><sub>Registros fotográficos da montagem utilizada nos ensaios.</sub></p>

## Modelagem e análise de controle

### Linearização do pêndulo

A convenção angular do firmware adota 0° na posição inferior e 180° na posição superior. Definindo o deslocamento local em torno do topo como $\varphi = \theta - \pi$, com ângulos expressos em radianos, o modelo de referência considera pequenas perturbações e aproxima a haste por uma massa concentrada a uma distância $l$ do pivô:

$$J\ddot{\varphi}-q\varphi=\tau,\qquad J=ml^2,\qquad q=mgl$$

<table align="center">
  <thead><tr><th>Parâmetro</th><th>Valor adotado</th></tr></thead>
  <tbody>
    <tr><td>Massa (m)</td><td align="right">8,5 g</td></tr>
    <tr><td>Comprimento (l)</td><td align="right">29 cm</td></tr>
    <tr><td>Gravidade (g)</td><td align="right">9,81 m/s²</td></tr>
    <tr><td>Momento de inércia do modelo (J)</td><td align="right">0,00071485 kg·m²</td></tr>
    <tr><td>Coeficiente gravitacional (q)</td><td align="right">0,02418165 N·m</td></tr>
  </tbody>
</table>

Aplicando a transformada de Laplace, com condições iniciais nulas, obtém-se:

$$G(s)=\frac{\Phi(s)}{\tau(s)}=\frac{1}{0{,}00071485s^2-0{,}02418165}$$

Os polos da planta estão em aproximadamente ±5,8162 s⁻¹. O polo no semiplano direito indica a instabilidade da posição vertical superior em malha aberta.

O modelo representa a relação entre torque aplicado diretamente ao pêndulo e deslocamento angular. É uma aproximação de referência: não descreve integralmente a dinâmica acoplada da bancada rotacional, em que a atuação é realizada na base.

### Controlador PID e lugar das raízes

O controlador contínuo ideal foi representado por:

$$C(s)=K\frac{s^2+zs+1{,}5z^2}{s}=K_p+\frac{K_i}{s}+K_ds$$

A sintonia foi selecionada pelo comportamento observado nos ensaios de bancada. A análise pelo LGR parte do polo complexo correspondente a essa configuração, $s_d=-0{,}9521+j7{,}6181$, e verifica sua coerência com as condições de ângulo (−180°) e módulo (1).

Para $z=5{,}9888$, os zeros do PID estão em aproximadamente −2,9944 ± j6,6957. A condição de módulo fornece $K=0{,}015601$. Os ganhos são calculados pelas relações $K_p=Kz$, $K_i=1{,}5Kz^2$ e $K_d=K$:

<table align="center">
  <thead><tr><th>Ganho</th><th>Valor</th></tr></thead>
  <tbody>
    <tr><td>Proporcional (Kp)</td><td align="right">0,0934312688</td></tr>
    <tr><td>Integral (Ki)</td><td align="right">0,8393117739</td></tr>
    <tr><td>Derivativo (Kd)</td><td align="right">0,015601</td></tr>
  </tbody>
</table>

<p align="center">
  <img src="assets/lugar_raizes.png" width="800" alt="Lugar das raízes com polos em malha aberta, zeros do PID e três polos em malha fechada"/>
</p>

Com realimentação unitária negativa, a função de transferência de malha fechada do modelo ideal é:

$$H(s)=\frac{K_ds^2+K_ps+K_i}{Js^3+K_ds^2+(K_p-q)s+K_i}$$

Os polos de malha fechada são aproximadamente −19,920 e −0,9521 ± j7,6181. Todos possuem parte real negativa, indicando estabilidade assintótica do modelo ideal.

### Resposta teórica ao degrau

A resposta ao degrau do modelo completo, calculada no MATLAB, considera os três polos e os dois zeros do sistema em malha fechada. Os gráficos apresentados neste repositório foram reproduzidos numericamente em Python a partir dos mesmos parâmetros.

<p align="center">
  <img src="assets/resposta_degrau.png" width="800" alt="Resposta ao degrau normalizado com sobressinal de 46,61% e acomodação em 3,55 segundos"/>
</p>

<table align="center">
  <thead><tr><th>Indicador teórico</th><th>Resultado</th></tr></thead>
  <tbody>
    <tr><td>Valor final normalizado</td><td align="right">1,0000</td></tr>
    <tr><td>Pico normalizado</td><td align="right">1,4661</td></tr>
    <tr><td>Instante do pico</td><td align="right">0,2261 s</td></tr>
    <tr><td>Sobressinal</td><td align="right">46,61%</td></tr>
    <tr><td>Tempo de acomodação (±2%)</td><td align="right">3,55 s</td></tr>
  </tbody>
</table>

O modelo apresenta resposta oscilatória amortecida, com sobressinal e convergência ao valor final. Trata-se de um ensaio matemático normalizado, não de uma medição da bancada.

## Implementação embarcada

### Hardware

<table align="center">
  <thead><tr><th>Componente</th><th>Função</th></tr></thead>
  <tbody>
    <tr><td>ESP32</td><td>Aquisição, processamento e controle</td></tr>
    <tr><td>Encoder incremental de 600 PPR</td><td>Posição angular da haste</td></tr>
    <tr><td>Motor de passo Minebea 17PM-K044UG01LN</td><td>Movimento da base rotacional</td></tr>
    <tr><td>Driver A4988</td><td>Acionamento do motor</td></tr>
    <tr><td>Estrutura e haste</td><td>Conjunto mecânico do pêndulo</td></tr>
  </tbody>
</table>

### Aquisição e algoritmo

A leitura em quadratura x4 produz 2.400 contagens por volta, correspondendo a uma resolução angular nominal de 0,15° por contagem. O temporizador de 20 kHz realiza a leitura e a geração dos pulsos STEP; o PID tem atualização nominal de 1 kHz. A velocidade angular é estimada pela variação da contagem, nominalmente a cada 20 ms.

A implementação inclui derivada a partir da velocidade estimada, integral com decaimento e bloqueio condicional para mitigar windup, conversão empírica do esforço PID em aceleração, compensação de posição e velocidade estimadas da base e saturações do comando. A base é estimada a partir dos pulsos emitidos, não medida por um segundo encoder.

<table align="center">
  <thead><tr><th>Parâmetro do firmware</th><th>Valor</th></tr></thead>
  <tbody>
    <tr><td>Frequência do temporizador</td><td align="right">20 kHz</td></tr>
    <tr><td>Período nominal do PID</td><td align="right">1 ms</td></tr>
    <tr><td>Atualização da velocidade angular</td><td align="right">20 ms</td></tr>
    <tr><td>Velocidade máxima de comando</td><td align="right">1.000 passos/s</td></tr>
    <tr><td>Aceleração máxima de comando</td><td align="right">6.000 passos/s²</td></tr>
    <tr><td>Limite da posição estimada da base</td><td align="right">±1.500 passos</td></tr>
  </tbody>
</table>

A interface serial permite monitorar estados e exportar registros do controlador, incluindo ângulo, erro, velocidade angular, aceleração de comando e saturação. O modo SIM calcula o controle sem acionar o motor e não constitui uma simulação dinâmica da planta.

### Pinagem lógica

<table align="center">
  <thead><tr><th>Periférico / sinal</th><th>GPIO</th></tr></thead>
  <tbody>
    <tr><td>Encoder A</td><td align="center">32</td></tr>
    <tr><td>Encoder B</td><td align="center">33</td></tr>
    <tr><td>A4988 — STEP</td><td align="center">25</td></tr>
    <tr><td>A4988 — DIR</td><td align="center">26</td></tr>
    <tr><td>A4988 — EN</td><td align="center">27</td></tr>
  </tbody>
</table>

A tabela documenta as definições do código-fonte; não representa um esquema completo de alimentação e conexão elétrica.

[Consultar o código-fonte do firmware](firmware/Pendulo_Final/Pendulo_Final.ino).

## Resultados e limitações

Nos ensaios acadêmicos, a configuração selecionada apresentou o melhor comportamento entre as versões testadas e conseguiu manter a haste equilibrada próxima à posição vertical superior, conforme relatado no trabalho. Esse resultado corresponde ao funcionamento conjunto do controlador, da eletrônica de acionamento e da bancada mecânica.

A avaliação física foi qualitativa, sem registros temporais suficientes para quantificar a duração do equilíbrio, o erro angular, o sobressinal, a acomodação ou a robustez experimental. O modelo simplificado não representa toda a dinâmica acoplada da bancada, incluindo efeitos de atrito, saturação e acionamento discreto.

> **Segurança:** este firmware de demonstração não foi revalidado em hardware na preparação do repositório. O modo LIVRE admite reinício automático após uma parada; STOP não deve ser interpretado como bloqueio permanente do movimento. Os limites de software não substituem proteções independentes. O projeto não é apresentado como sistema validado para operação autônoma.

## Reprodução da análise

- **MATLAB:** executar [Simulacao_PID_Pendulo.m](simulacao/Simulacao_PID_Pendulo.m) com o Control System Toolbox para obter funções de transferência, polos, zeros e indicadores teóricos.
- **Python:** executar os comandos abaixo na raiz do repositório para reproduzir os gráficos numéricos.

```bash
pip install -r simulacao/requirements.txt
python simulacao/reproduzir_graficos.py
```

O código embarcado foi preservado a partir da entrega acadêmica e utiliza o ecossistema Arduino para ESP32. Não foi realizada nova compilação do firmware nesta revisão.

## Estrutura do repositório

<table align="center">
  <thead><tr><th>Diretório</th><th>Conteúdo</th></tr></thead>
  <tbody>
    <tr><td><a href="firmware/">firmware/</a></td><td>Implementação embarcada do controlador</td></tr>
    <tr><td><a href="simulacao/">simulacao/</a></td><td>Modelagem, análise e reprodução dos gráficos</td></tr>
    <tr><td><a href="assets/">assets/</a></td><td>Diagrama, fotografias e gráficos</td></tr>
  </tbody>
</table>

## Referência

MIT OpenCourseWare — *2.004 Systems Modeling and Control II*, Fall 2007, Problem Set #10 (solução). Referência didática para a modelagem e a aplicação das condições de ângulo e módulo, adaptadas à estrutura PID utilizada. [Material original](https://ocw.mit.edu/courses/2-004-systems-modeling-and-control-ii-fall-2007/sol10.pdf).

## Autoria

**Stheffany da Câmara Guilhermino** — [GitHub](https://github.com/cstherg)

Projeto desenvolvido na disciplina de Controle II, Universidade Federal Rural do Semi-Árido (UFERSA), professor Cecílio Martins, 2026.
