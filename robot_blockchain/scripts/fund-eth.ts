import { network } from "hardhat";

async function main() {
    const destino = process.env.DESTINO;
    const monto = process.env.MONTO ?? "1";

    if (!destino) {
        throw new Error("Define la variable de entorno DESTINO con la direccion destino.");
    }

    const { ethers } = await network.connect();
    const [robotWallet] = await ethers.getSigners();

    console.log(`Enviando ${monto} ETH de ${robotWallet.address} a ${destino}...`);

    const tx = await robotWallet.sendTransaction({
        to: destino,
        value: ethers.parseEther(monto)
    });
    await tx.wait();

    const saldo = await ethers.provider.getBalance(destino);
    console.log("Transaccion:", tx.hash);
    console.log(`Saldo actual de ${destino}:`, ethers.formatEther(saldo), "ETH");
}

main().catch((error) => {
    console.error(error);
    process.exitCode = 1;
});
