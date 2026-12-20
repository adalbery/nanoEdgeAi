# Programa para ler aquivos gerados pelo serial_txt.py contendo 3 eixos
# no formato utilizado pelo NanoEdgeAI e separar as amostras de apenas
# um dos eixos.
#
# O NanoEdgeAi utiliza estrutura na forma x0 y0 z0 x1 y1 z1 x2 y2 z2...,
# ou seja, os valores de cada eixo se alternam a cada 3 posições.
# Considerando que a contagem começa em 0:
# O eixo x está nas posições 0, 3, 6, 9...  (i % 3 == 0)
# O eixo y está nas posições 1, 4, 7, 10... (i % 3 == 1)
# O eixo z está nas posições 2, 5, 8, 11... (i % 3 == 2)
# Portanto, para extrair apenas as amostras do eixo y, ler cada linha,
# separar os valores por espaço e filtrar apenas os índices cuja posição
# módulo 3 seja igual a 1.
#
import os
import shutil

# Configurações gerais
qtdArquivos = 15
prefixo_entrada = "bmi160_3eixo_1600Hz_1024amostra_vel1_200buffer_"
prefixo_saida = "bmi160_1eixo_1600Hz_1024amostra_vel1_200buffer_"

# Define os nomes das pastas com base nos prefixos (removendo o underscore final)
pasta_saida = prefixo_saida.rstrip('_')
pasta_entrada_movida = prefixo_entrada.rstrip('_')

# Cria as pastas automaticamente se elas ainda não existirem
os.makedirs(pasta_saida, exist_ok=True)
os.makedirs(pasta_entrada_movida, exist_ok=True)

print("Iniciando o processamento e organização em pastas...")

for contArquivos in range(qtdArquivos):
    # Nomes base dos arquivos
    nome_base = f"{contArquivos:03d}.txt"
    nome_entrada = prefixo_entrada + nome_base
    nome_saida = prefixo_saida + nome_base

    # Caminhos completos
    caminho_entrada_atual = nome_entrada
    caminho_saida_final = os.path.join(pasta_saida, nome_saida)
    caminho_entrada_destino = os.path.join(pasta_entrada_movida, nome_entrada)

    try:
        # Abre o arquivo original para leitura e cria o novo arquivo dentro da pasta de saída
        with open(caminho_entrada_atual, "r") as f_in, open(caminho_saida_final, "w") as f_out:
            for linha in f_in:
                valores = linha.strip().split()

                if not valores:
                    continue  # Pula linhas em branco

                # Filtra apenas os valores do eixo y (índices 1, 4, 7, 10, ...)
                valores_y = [val for i, val in enumerate(
                    valores) if i % 3 == 1]

                if valores_y:
                    f_out.write(" ".join(valores_y) + "\n")

        print(f"[SUCESSO] Gerado: {caminho_saida_final}")

        # Move o arquivo de entrada original para a pasta correspondente
        if os.path.exists(caminho_entrada_atual):
            shutil.move(caminho_entrada_atual, caminho_entrada_destino)
            print(f"[MOVIDO] Entrada movida para: {caminho_entrada_destino}\n")

    except FileNotFoundError:
        print(
            f"[AVISO] Arquivo '{caminho_entrada_atual}' não encontrado. O loop continuará para o próximo.\n")

print("Processamento e organização de todos os arquivos concluídos!")
