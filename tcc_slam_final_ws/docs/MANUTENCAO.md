# Registro de manutenção — versão final

Base: `tcc_slam_ws_full.zip` fornecido pelo autor em 03/12/2026. Esta revisão prepara uma árvore de fontes limpa para publicação, sem alterar as aquisições históricas.

## Remoções e organização

- `build/`, `install/`, `log/`, `logs/`, `__pycache__/`, `backups/` e `TESTES_OFFLINE.log`: artefatos gerados ou operacionais, não fontes. Os logs originais ainda estão no ZIP de origem; podem ter valor de auditoria e devem ser arquivados pelo autor.
- `.git/`: omitido **apenas da nova distribuição de fontes**, para não importar histórico e objetos antigos (~214 MB descompactados). O ZIP original não foi alterado; preserve o histórico ao atualizar um repositório existente.
- `comparar_bateria_63.py`, `comparar_bateria_163.py`, `testar_comparador_163.py`: substituídos pelos comparadores e testes da matriz definitiva 1–72/101–172. Mantido `comparar_experimento.py` para comparações avulsas compatíveis.
- `validacao_tcc/`: todos os seus arquivos tinham cópias idênticas em `validacao_automatica/`, que inclui o executor completo. Preservados os controles A/B/C/D, arquivos NPZ de referência e ferramentas de reprodução.
- `src/tcc_slam_analysis/tcc_slam_analysis/ground_truth_odom.py`: publicador Python antigo, dependente de `/ground_truth/tf`, não utilizado pelo launch ativo. O publicador C++ de `tcc_slam_ground_truth` e o launch permanecem intactos.
- `habilitar_falhas_nominais.py`: patch de aplicação única incorporado às fontes após verificar os trechos originais; removido como instalador transitório. As instruções de patches antigos foram substituídas pelo README consolidado.
- `docs/correspondencia_manifestos.csv`: preservado sem alterações; contém 144 registros da correspondência auditada. Os 49 casos de exceção permanecem no auditor, incluindo identidades originais, sementes e referências nominais históricas.
- Testes offline mantidos e organizados em `tests/`. Testes e arquivos de suporte MRPT mantidos para não romper os pacotes de terceiros.
- `bags/`, `results/` e `resultados_validacao/` estavam vazios no ZIP de origem. Não foram transportados; serão criados durante o uso (copie suas bases reais separadamente). A captura fornecida de `diagramas_tcc/` foi separada em um ZIP de referência, sem alteração de conteúdo.

## Correções

1. Caminhos padrão passam a partir da localização dos scripts; os argumentos `--workspace` dos comandos que já os aceitavam foram preservados. O shell de análise e o executor de validação também não exigem uma pasta chamada `~/tcc_slam_ws`.
2. `executar_bateria_tcc.py`: referência nominal para novas aquisições adversas estendida de 63 a 72, incluindo IDs 164–172. Não foram alteradas sementes históricas, manifesto ou matriz de análise. O mesmo código de identificação de pastas é usado na bateria e no executor, reconhecendo IDs com zeros à esquerda. Mapas validados em 1–4.
3. O patch de falhas nominais fornecido no workspace foi integrado: após início verificável, uma falha de rota fixa pode ser analisada também no perfil nominal; uma janela de fronteiras comprovadamente sem objetivo pode ser preservada. A verificação de completude da bateria aceita uma rota nominal interrompida com resultado funcional de falha e intervalo válido. Falha antes de iniciar uma rota continua inválida. Isso modifica **o tratamento da aquisição e do intervalo para novas execuções nominais**, não o algoritmo SLAM ou o planejamento; não transforma falhas em sucessos. Se reanalisar registros anteriores, preserve versões dos relatórios e use a auditoria em lote.
4. Metadados dos pacotes próprios alinhados aos `setup.py` (descrição, versão e declaração Apache-2.0 já existente); dependências de runtime declaradas no bringup e Matplotlib na análise. Mantidos os avisos e licença BSD dos componentes MRPT. Não foi atribuída licença geral aos scripts de raiz.
5. `.gitignore` cobre bags, resultados, logs, diagramas, validação gerada, caches e credenciais. Não limpa histórico Git pré-existente.

## Validação efetuada

- 33 testes offline originais: aprovados antes e depois da limpeza.
- 4 testes de regressão adicionados: matriz adversa completa, identificação de IDs com zeros, intervalo de rota nominal interrompida e janela nominal sem objetivo. Total de **37 testes aprovados**.
- 85 arquivos Python analisados com `ast.parse`; 14 XML/SDF/Xacro e 5 JSON verificados sintaticamente; scripts Bash conferidos com `bash -n` individualmente.
- Modo `--simular`: 72 nominais, 72 adversos, 144 IDs de análise, 44 comparações nominais, 44 adversas, 24 nominal × adverso e 12 cenários de captura. Verificado a partir de um diretório externo ao workspace.
- 134 arquivos de configuração/modelo/C++ (SDF, Xacro, INI, YAML, JSON, C++, cabeçalhos, RViz e NPZ sob `src/`) comparados byte a byte com o original: nenhum alterado.
- Simulação de `git init` / `git add .` realizada em uma cópia de trabalho; não houve fontes excluídas pelo `.gitignore`.

**Limites:** ambiente de revisão sem `/opt/ros`; não foi possível executar Colcon, compilar C++, iniciar Gazebo/Nav2/RViz2, executar os controles A/B/C/D, nem decodificar as bags reais. Os testes offline usam dados sintéticos, não certificam os 144 experimentos. Antes de novas aquisições, compile e realize smoke tests no Ubuntu com ROS 2 Lyrical. Não se garante estabilidade de execução integrada sem esse teste.
