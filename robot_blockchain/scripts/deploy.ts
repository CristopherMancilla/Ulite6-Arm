import fs from "fs";
import { network } from "hardhat";

async function main() {

    console.log("======================================");
    console.log("   DESPLIEGUE DE ROBOT FINANCE");
    console.log("======================================");

    const { ethers } = await network.connect();

    // ==========================================
    // WALLET DEL ROBOT
    // ==========================================

    const signers = await ethers.getSigners();
    const [robotWallet, ...testAccounts] = signers;

    console.log("\nWallet del robot:");
    console.log(robotWallet.address);


    // ==========================================
    // ROBOT TOKEN
    // ==========================================

    console.log("\nDesplegando RobotToken...");

    const RobotToken =
        await ethers.getContractFactory("RobotToken");

    const robotToken =
        await RobotToken.deploy(
            robotWallet.address
        );

    await robotToken.waitForDeployment();

    const tokenAddress =
        await robotToken.getAddress();

    console.log(
        "RobotToken desplegado en:",
        tokenAddress
    );

    // Cinco cuentas de Hardhat reciben RBT para simular pagos desde MetaMask.
    const fundedAccounts = testAccounts.slice(0, 5);
    const rbtPerAccount = ethers.parseEther("2000");
    for (const account of fundedAccounts) {
        await (await robotToken.transfer(account.address, rbtPerAccount)).wait();
        console.log(`Cuenta de prueba fondeada: ${account.address} · 2000 RBT`);
    }


    // ==========================================
    // SALDO INICIAL
    // ==========================================

    const saldoInicial =
        await robotToken.balanceOf(
            robotWallet.address
        );

    console.log(
        "Saldo inicial:",
        ethers.formatEther(saldoInicial),
        "RBT"
    );


    // ==========================================
    // ROBOT FINANCE
    // ==========================================

    console.log("\nDesplegando RobotFinance...");

    const RobotFinance =
        await ethers.getContractFactory(
            "RobotFinance"
        );

    const robotFinance =
        await RobotFinance.deploy(tokenAddress);

    await robotFinance.waitForDeployment();

    const financeAddress =
        await robotFinance.getAddress();

    console.log(
        "RobotFinance desplegado en:",
        financeAddress
    );

    // El contrato mueve RBT del robot a proveedores mediante transferFrom.
    // Esta autorización es necesaria para las compras y mantenimientos autónomos.
    await (await robotToken.approve(financeAddress, ethers.MaxUint256)).wait();

    const proveedorMateriales = fundedAccounts[1];
    const tecnicoMantenimiento = fundedAccounts[2];
    if (!proveedorMateriales || !tecnicoMantenimiento) {
        throw new Error("Se requieren al menos tres cuentas de prueba.");
    }

    // Inventario inicial intencionalmente bajo para demostrar reposición automática.
    await (await robotFinance.agregarMaterial(
        "Papel A4", 2, 5, ethers.parseEther("2"), 1, proveedorMateriales.address
    )).wait();
    await (await robotFinance.agregarMaterial(
        "Marcador negro", 1, 3, ethers.parseEther("8"), 1, proveedorMateriales.address
    )).wait();


    // ==========================================
    // COMPROBAR WALLET
    // ==========================================

    const walletRegistrada =
        await robotFinance.robotWallet();

    console.log(
        "\nWallet registrada en RobotFinance:",
        walletRegistrada
    );

    // ==========================================
    // DESPLEGAR ROBOT NFT
    // ==========================================

    console.log("\nDesplegando RobotNFT...");

    const RobotNFT =
        await ethers.getContractFactory(
            "RobotNFT"
        );

    const robotNFT =
        await RobotNFT.deploy();

    await robotNFT.waitForDeployment();

    const nftAddress =
        await robotNFT.getAddress();

    console.log(
        "RobotNFT desplegado en:",
        nftAddress
    );

    // ==========================================
    // RESUMEN
    // ==========================================

    console.log("\n======================================");
    console.log("       DESPLIEGUE COMPLETADO");
    console.log("======================================");

    console.log(
        "Robot Wallet :",
        robotWallet.address
    );

    console.log(
        "RobotToken   :",
        tokenAddress
    );

    console.log(
        "RobotFinance :",
        financeAddress
    );

    console.log(
        "RobotNFT     :",
        nftAddress
    );

    console.log("======================================");

    const deployments = {
        robotWallet: robotWallet.address,
        robotToken: tokenAddress,
        robotFinance: financeAddress,
        robotNFT: nftAddress,
        testAccounts: fundedAccounts.map((account) => account.address),
        rbtPerTestAccount: "2000",
        supplierWallet: proveedorMateriales.address,
        maintenanceWallet: tecnicoMantenimiento.address,
        inventory: ["Papel A4", "Marcador negro"]
    };

    fs.writeFileSync(
        "deployments.json",
        JSON.stringify(deployments, null, 2)
    );

    console.log("\nDirecciones guardadas en deployments.json");
    
}


main().catch((error) => {

    console.error(error);

    process.exitCode = 1;

});
