# Programa em python para ler porta serial e salvar em arquivos texto.
# O dispositivo que envia os dados deve enviar no formato
# adequado para ser lido pelo NanoEdge AI Studio (NEAI).
# A quantidade de amostras por buffer depende do dispositivo que envia os dados.
# \n deve ser enviado pelo dispositivo no final de cada buffer enviado.
# Cada buffer no formato NEAI corresponde uma linha no arquivo .txt.
# https://wiki.st.com/stm32mcu/wiki/AI:NanoEdge_AI_Studio#Data_format
# Para instalar a biblioteca pyserial, execute o comando: python.exe -m pip install pyserial
# O uso do parâmetro -m pip garante que a instalação seja feita exatamente
# na versão do Python que está executando o seu script.
#
import serial
# print('Teste. Funcionou.')
qtdBuffers = 200  # quantidade de buffers por arquivo
qtdArquivos = 10  # quandidade de arquivos gerados
contBuffers = 0  # contador para o numero de buffers
# prefixo do nome dos arquivos
prefixoArquivo = "bmi160_3eixo_1600Hz_1024amostra_vel1_200buffer_"
# Alterar a porta COM para a porta que devera receber os dados
ser = serial.Serial('COM5', 115200, timeout=5)
# Ler e descarta uma linha (buffer) da porta serial, pois pode nao conter o numero adequado de amostras
# considerando que o dispositivo envia dados continuamente o a leitura pode iniciar no meio de uma linha (buffer)
line = ser.readline().decode(errors='ignore').strip()
for contArquivos in range(0, qtdArquivos):  # implementa o contador de arquivos
    nomeArquivo = prefixoArquivo + \
        f"{contArquivos:03d}" + ".txt"  # cria o nome do arquivo
    contBuffers = 0  # inicaliza o contador de buffers
    with open(nomeArquivo, "w") as f:
        while (contBuffers < qtdBuffers):
            # Lê até conseguir uma linha não vazia (ou trata o timeout)
            line = ser.readline().decode(errors='ignore').strip()
            if line:
                f.write(line + "\n")
                # mostra o nome do arquivo e buffer para acompanhamento
                print(f"{nomeArquivo}. buffer: {contBuffers:03d}")
                contBuffers += 1
