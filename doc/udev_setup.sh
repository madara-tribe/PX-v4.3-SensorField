1. カメラのベンダーIDとプロダクトIDを確認:
lsusb
lsusbコマンドでUSBデバイスの一覧が表示されます。ELPカメラに該当する行を探し、ベンダーIDとプロダクトID(xxxx:yyyyの形式)をメモしておきます。

2. カメラの機能と対応フォーマットを確認:

v4l2-ctl --list-devices
v4l2-ctl --device=/dev/video0 --list-formats-ext
最初のコマンドでビデオデバイスの一覧を表示し、ELPカメラに割り当てられているデバイスノード(通常は/dev/videoX)を確認します。
2つ目のコマンドでそのデバイスノードの対応フォーマットを表示します。YUYVやMJPEGなどの出力フォーマットがサポートされているか確認しましょう。

3. カメラの解像度と対応フレームレートを確認:

v4l2-ctl --device=/dev/video0 --list-formats-ext
同じくこのコマンドで、各出力フォーマットでのサポート解像度とフレームレートを確認できます。

4. カメラのシリアル番号やファームウェアバージョンを確認:

udevadm info --query=property --name=/dev/video0 | grep ID_SERIAL
udevadm info --query=property --name=/dev/video0 | grep ID_REVISION
カメラ個体を識別するためのシリアル番号や、ファームウェアのバージョン情報も確認しておくと良いでしょう。


以上の情報を元に、Brio 100の設定ファイルを参考にしながらELPカメラ用のudevルールとセットアップスクリプトを作成していけば良いと思います。必要に応じてベンダーID、プロダクトID、デバイスパス、シンボリックリンク名などを変更してください。

