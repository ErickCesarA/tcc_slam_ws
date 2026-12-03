#!/usr/bin/env python3
"""Reanalisa as rosbags existentes, sem simulação. Gera listas de pendências.
IDs canônicos: 1–72 e 101–172. Nenhuma bag é movida, alterada ou apagada.
"""
import argparse,csv,json,os,signal,subprocess,sys,time
from pathlib import Path
from datetime import datetime
from matriz_tcc import EXPECTED,seed
from auditoria_bags_tcc import path_for,preflight,read_json,sha,DadosInsuficientes,Revisar,identidade_auditada
from comparador_tcc import carregar,row_csv,boolean,write_csv

ROS_SETUP='/opt/ros/lyrical/setup.bash'
FIELDS=['id','id_aquisicao','nominal_registrado','avisos_identidade','metodo','mapa','movimentacao','incertezas','repeticao','seed_sugerida','seed_registrada','nominal','estado','resultado_operacional','pasta_bag','pasta_resultado','motivo','log_analise','log_sensorial','backup_resultados','resultados_parciais','duracao_real_s']

def selecionar(intervalos):
    if not intervalos: return sorted(EXPECTED)
    vals=set()
    for spec in intervalos:
        bits=spec.split('-')
        if len(bits)>2: raise ValueError('Intervalo inválido: '+spec)
        a,b=int(bits[0]),int(bits[-1])
        if not 1<=a<=b<=172: raise ValueError('Intervalos devem estar entre 1 e 172: '+spec)
        vals.update(range(a,b+1))
    return sorted(vals.intersection(EXPECTED))

def run_ros(ws,args,log,timeout):
    cmd=['bash','-c','set -e; source /opt/ros/lyrical/setup.bash; source "$1/install/setup.bash"; shift; exec "$@"','tcc',str(ws),*map(str,args)]
    with log.open('w',encoding='utf-8') as f:
        f.write('Comando: '+repr(cmd)+'\n'); f.flush()
        with subprocess.Popen(cmd,cwd=ws,stdout=f,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,start_new_session=True,env={**os.environ,'PYTHONUNBUFFERED':'1'}) as p:
            try: rc=p.wait(timeout=timeout)
            except (subprocess.TimeoutExpired,KeyboardInterrupt):
                try: os.killpg(p.pid,signal.SIGTERM)
                except ProcessLookupError: pass
                try: p.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    try: os.killpg(p.pid,signal.SIGKILL)
                    except ProcessLookupError: pass
                    p.wait()
                raise
    return rc

def save_report(dest,rows):
    manual=[r for r in rows if r['estado'] in ('bag_ausente','dados_insuficientes')]
    review=[r for r in rows if r['estado'] in ('revisar','erro_processamento','validacao_sensorial_reprovada','interrompido')]
    pending=[r for r in rows if r['estado']=='pendente_analise']
    for name,items in [('auditoria_analise.csv',rows),('reexecutar_manualmente.csv',manual),('revisar_processamento.csv',review),('pendentes_analise.csv',pending)]:
        tmp=dest/(name+'.tmp'); write_csv(tmp,items,FIELDS); tmp.replace(dest/name)
    lines=['Experimentos com aquisição ausente ou insuficiente. Conferir motivo antes de repetir.','Uma rota interrompida com aquisição íntegra não está nesta lista.','Não foram apagadas nem movidas as bags originais.','']
    for r in manual:
        lines.extend([f"ID {r['id']} | {r['metodo']} | mapa {r['mapa']} | {r['movimentacao']} | incertezas={r['incertezas']} | rep {r['repeticao']}",f"  Bags: {r['pasta_bag'] or '(ausente)'}",f"  Motivo: {r['motivo']}",f"  Seed planejada (base 1000): {r['seed_sugerida']} | registrada: {r['seed_registrada']}",''])
    if not manual: lines.append('Nenhum caso confirmado nesta categoria.')
    lines.append('Casos inconclusivos ou problemas de software: consultar revisar_processamento.csv; não repetir automaticamente.')
    (dest/'reexecutar_manualmente.txt').write_text('\n'.join(lines)+'\n',encoding='utf-8')
    counts={k:sum(r['estado']==k for r in rows) for k in sorted({r['estado'] for r in rows})}
    (dest/'resumo.json').write_text(json.dumps({'processados':len(rows),'estados':counts,'ids_refazer':[r['id'] for r in manual],'ids_revisar':[r['id'] for r in review]},ensure_ascii=False,indent=2)+'\n',encoding='utf-8')

def analisar(ws,i,dest,args):
    m,modo,w,rep=EXPECTED[i]; adv=i>100
    row={k:'' for k in FIELDS}; row.update(id=i,metodo=m,mapa=w,movimentacao=modo,incertezas='sim' if adv else 'nao',repeticao=rep,seed_sugerida=seed(i) if adv else '',nominal=i-100 if adv else i)
    t=time.monotonic(); r=None; backup=None; started=False; success=False
    try:
        # Preserve evidence of all matching root directories, even in ambiguity.
        try:
            b=path_for(ws/'bags',i); row['pasta_bag']=str(b) if b else ''
            if b and (b/'manifest.json').is_file():
                try: row['seed_registrada']=read_json(b/'manifest.json').get('seed_incertezas')
                except Exception: pass
            r0=path_for(ws/'results',i); row['pasta_resultado']=str(r0) if r0 else ''
        except ValueError as e: raise Revisar(str(e)) from e
        b,a,bag,storage,counts=preflight(ws,i); row['pasta_bag']=str(b)
        row.update(id_aquisicao=a.get('experimento'),nominal_registrado=a.get('experimento_nominal'),avisos_identidade='; '.join(identidade_auditada(i,b,a)))
        row['seed_registrada']=a.get('seed_incertezas'); row['resultado_operacional']=a.get('resultado_operacional') or ('rota_concluida_nav2' if modo=='rota_fixa' and a.get('rota_concluida') else 'janela_concluida' if modo=='fronteiras' else '')
        r=ws/'results'/b.name; row['pasta_resultado']=str(r)
        if r0 is not None and r0!=r: raise Revisar('Pastas bag/results com nomes diferentes; resolver antes da análise')
        existing=carregar(ws,i)
        if existing['status']=='valido' and (not args.forcar or args.somente_auditoria):
            row['estado']='ja_analisado_valido'; row['motivo']='Resultados existentes passaram auditoria; não foram reprocessados.'; return row
        if args.somente_auditoria:
            row['estado']='pendente_analise'; row['motivo']='Aquisição preliminar disponível; '+('; '.join(existing['erros']) or 'reprocessamento solicitado'); return row
        if not (ws/'install/setup.bash').is_file() or not Path(ROS_SETUP).is_file(): raise Revisar('Ambiente ROS/overlay não localizado; não implica falha do experimento')
        if adv and storage!='mcap': raise Revisar('Validador sensorial atual usa MCAP; formato diferente requer revisão')
        if adv and not (ws/'validar_incertezas.py').is_file(): raise Revisar('validar_incertezas.py não localizado')
        # Move only prior result folder, after acquisition checks. Never touch bags.
        if r.exists():
            backup=dest/'backup_resultados'/r.name; backup.parent.mkdir(parents=True,exist_ok=True)
            r.rename(backup); row['backup_resultados']=str(backup)
        r.mkdir(parents=True,exist_ok=False); started=True
        log=dest/'logs'/f'exp_{i:03}_analise.log'; row['log_analise']=str(log)
        command=['ros2','run','tcc_slam_analysis','analisar_experimento',str(bag),'--manifest',str(b/'manifest.json'),'--storage-id',storage,'--metodo',m,'--movimentacao',modo,'--alinhamento','inicial','--saida-trajetoria',str(r/'trajetoria.csv'),'--saida-metricas',str(r/'metricas.csv')]
        if modo=='fronteiras': command+=['--duracao',str(a['duracao_configurada_s'])]
        rc=run_ros(ws,command,log,args.timeout)
        if rc:
            text=log.read_text(encoding='utf-8',errors='replace')
            if modo=='rota_fixa' and a.get('rota_concluida') is False and not adv and ('ROUTE_COMPLETED' in text or 'route_completed' in text): raise Revisar('Analisador instalado não aceita falha nominal; aplicar correção opcional e recompilar')
            known=('Ground Truth insuficiente','Odometria insuficiente','Nao ha /clock valido','Rosbag terminou antes','Duracao observada insuficiente','Não foi possível alinhar a odometria','Nenhum evento de inicio verificavel','Nao foram encontrados eventos','Não foram encontrados eventos da exploração','cobertura temporal insuficiente')
            if any(s in text for s in known): raise DadosInsuficientes(f'Analisador rejeitou dados (código {rc}); consultar log')
            raise RuntimeError(f'Analisador saiu com código {rc}; causa deve ser investigada')
        if not (r/'metricas.csv').is_file(): raise RuntimeError('Analisador não produziu metricas.csv')
        z=row_csv(r/'metricas.csv')
        if boolean(z.get('experimento_intervalo_completo')) is not True: raise DadosInsuficientes('Analisador confirmou intervalo incompleto')
        if not (r/'trajetoria.csv').is_file(): raise RuntimeError('Analisador não produziu trajetória')
        rec={'id':i,'id_aquisicao':a.get('experimento'),'nominal_registrado':a.get('experimento_nominal'),'manifest_sha256':sha(b/'manifest.json'),'metricas_sha256':sha(r/'metricas.csv'),'metadata_sha256':sha(bag/'metadata.yaml'),'data':datetime.now().isoformat(),'origem':'analisar_bateria.py'}
        if adv:
            vlog=dest/'logs'/f'exp_{i:03}_sensorial.log'; row['log_sensorial']=str(vlog)
            rc=run_ros(ws,['python3',str(ws/'validar_incertezas.py'),str(i),'--workspace',str(ws)],vlog,args.timeout)
            if rc or not (r/'validacao_sensorial.json').is_file(): raise RuntimeError(f'Validador sensorial não finalizou (código {rc}); conferir log')
            v=read_json(r/'validacao_sensorial.json')
            if v.get('status')!='ok' or not v.get('verificacoes') or any(x is not True for x in v['verificacoes'].values()):
                row['estado']='validacao_sensorial_reprovada'; row['motivo']='Perturbações não confirmadas; verificar relatório e logs antes de repetir'; return row
            rec['validacao_sha256']=sha(r/'validacao_sensorial.json')
        (r/'reanalise_bateria.json').write_text(json.dumps(rec,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
        final=carregar(ws,i)
        if final['status']!='valido': raise Revisar('Reanálise gerada, mas auditoria rejeitou: '+'; '.join(final['erros']))
        success=True; row['resultado_operacional']=final['resultado']; row['estado']='analisado_valido'; row['motivo']='; '.join(final['avisos']) or 'Análise concluída e conferida'
    except DadosInsuficientes as e:
        row['estado']='bag_ausente' if str(e)=='Pasta bags ausente' else 'dados_insuficientes'; row['motivo']=str(e)
    except Revisar as e:
        row['estado']='revisar'; row['motivo']=str(e)
    except subprocess.TimeoutExpired:
        row['estado']='erro_processamento'; row['motivo']=f'Tempo limite real de {args.timeout:g} s atingido; não implica falha de aquisição'
    except KeyboardInterrupt:
        row['estado']='interrompido'; row['motivo']='Interrompido pelo operador'
    except Exception as e:
        row['estado']='erro_processamento'; row['motivo']=f'{type(e).__name__}: {e}'
    finally:
        if started and not success and r is not None and r.exists():
            partial=dest/'resultados_parciais'/r.name; partial.parent.mkdir(parents=True,exist_ok=True)
            try:
                r.rename(partial); row['resultados_parciais']=str(partial)
            except OSError as e:
                row['estado']='revisar'; row['motivo']+=f'; NÃO FOI POSSÍVEL arquivar saída parcial: {e}'; row['resultados_parciais']=str(r)
            # Do not restore stale output into the canonical results tree.
            # Previous results remain in the backup for manual inspection.
        row['duracao_real_s']=round(time.monotonic()-t,3)
    return row

def main(argv=None):
    ap=argparse.ArgumentParser(description=__doc__); ap.add_argument('--workspace',type=Path,default=Path(__file__).resolve().parent); g=ap.add_mutually_exclusive_group(); g.add_argument('--todos',action='store_true'); g.add_argument('--intervalos',nargs='+'); ap.add_argument('--forcar',action='store_true'); ap.add_argument('--simular',action='store_true'); ap.add_argument('--somente-auditoria',action='store_true'); ap.add_argument('--timeout',type=float,default=1800,help='Limite real por subprocesso de análise/validação, em segundos'); args=ap.parse_args(argv)
    try: ids=selecionar(args.intervalos)
    except ValueError as e: ap.error(str(e))
    if not ids: ap.error('Nenhum ID planejado no intervalo solicitado')
    if not 0<args.timeout<float('inf'): ap.error('--timeout deve ser positivo e finito')
    print(f'Plano: {len(ids)} experimentos; 73–100 ignorados.')
    if args.simular:
        for i in ids: print(i,*EXPECTED[i], 'adverso' if i>100 else 'nominal')
        return 0
    ws=args.workspace.expanduser().resolve()
    if not ws.is_dir() or not (ws/'bags').is_dir(): ap.error(f'Workspace ou bags não localizado em {ws}')
    dest=ws/'results'/'auditorias_analise'/datetime.now().strftime('%Y%m%d_%H%M%S_%f'); (dest/'logs').mkdir(parents=True)
    rows=[]; save_report(dest,rows)
    for n,i in enumerate(ids,1):
        print(f'[{n}/{len(ids)}] Exp {i}:',flush=True)
        row=analisar(ws,i,dest,args); rows.append(row); save_report(dest,rows)
        print('  '+row['estado']+' | '+row['motivo'],flush=True)
        if row['estado']=='interrompido': break
    summary=read_json(dest/'resumo.json')
    print('\nRESUMO:',summary['estados']); print('IDs para repetir após conferir dados:',summary['ids_refazer']); print('IDs que precisam de diagnóstico:',summary['ids_revisar']); print('Relatórios:',dest)
    return 0 if all(r['estado'] in ('ja_analisado_valido','analisado_valido') for r in rows) and len(rows)==len(ids) else 1
if __name__=='__main__': raise SystemExit(main())
